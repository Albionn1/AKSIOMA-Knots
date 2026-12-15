// Prime decomposition test: the knot table and connected sums, entered as
// custom curves the way a user would, through analyseKnot() and
// identifyKnot(). What is "proved" must be true:
//   - a prime knot from the table is never cut into two knotted pieces,
//     never called the unknot, and a name given as proved is its own;
//   - a sum built by JOIN from known summands is proved composite, and a
//     sum named as proved is the sum that was built.
//
//   prime_test table [step]              every step-th knot of the table
//   prime_test join [count] [seed]       random sums of 2 or 3 table knots
//   prime_test curves <dir> <count>      <dir>/0.xyz ... : the classification
//
// Exit code 1 if anything proved is wrong.
#include "knotdiagram.h"
#include "knotjoin.h"
#include "knotmath.h"
#include "knottable.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QRegularExpression>
#include <QTextStream>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <future>
#include <map>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

using namespace KnotMath;

namespace
{

std::mutex outputMutex;
std::atomic<int> failures{0};

void put(const QString &line)
{
    std::lock_guard<std::mutex> lock(outputMutex);
    std::printf("%s\n", line.toUtf8().constData());
    std::fflush(stdout);
}

void fail(const QString &what)
{
    ++failures;
    put(QStringLiteral("FAIL\t") + what);
}

// job(i) for i = 0, step, 2 step, ... < count on all cores
template <typename Job>
void parallel(int count, int step, Job job)
{
    std::atomic<int> next{0};
    std::vector<std::future<void>> jobs;

    const unsigned threads = std::max(2u, std::thread::hardware_concurrency());

    for (unsigned t = 0; t < threads; ++t)
    {
        jobs.push_back(std::async(std::launch::async, [&]()
        {
            for (;;)
            {
                const int i = step * next.fetch_add(1);

                if (i >= count)
                    return;

                job(i);
            }
        }));
    }

    for (auto &j : jobs)
        j.get();
}

// A curve as the user would enter it: as coordinates.
QVector<Vec3> asCustomCurve(const QVector<Vec3> &points)
{
    return buildPreset(Preset::CustomCoordinates, 160, 3, 2,
                       diagramToCoordinateText(points))
        .points;
}

struct Result
{
    KnotAnalysis analysis;
    QString classification;
    qint64 milliseconds = 0;
};

Result analyse(const QVector<Vec3> &curve)
{
    QElapsedTimer timer;
    timer.start();

    Result result;

    result.analysis = analyseKnot(curve);

    if (result.analysis.alexander.valid)
    {
        result.classification = identifyKnot(
            result.analysis.alexander, result.analysis.jones, result.analysis.decomposition);
    }

    result.milliseconds = timer.elapsed();

    return result;
}

// "The figure-eight knot 4₁, proved (…)" -> "4₁"; "The composite knot
// 3₁ # 4₁, proved (…)" -> "3₁ # 4₁"; empty if no name is given as proved.
QString provedName(const QString &classification)
{
    static const QRegularExpression named(QStringLiteral(
        "^The (?:granny knot |square knot |composite knot )?(.*), proved \\("));

    const QRegularExpressionMatch match = named.match(classification);

    if (!match.hasMatch() || classification.startsWith(QLatin1String("The unknot")))
        return QString();

    QString name = match.captured(1);

    // a prime knot: its notation is the last word ("trefoil knot 3₁",
    // "right-handed trefoil knot 3₁")
    if (!name.contains(QLatin1Char('#')))
        name = name.section(QLatin1Char(' '), -1);

    return name;
}

QString category(const Result &r)
{
    const KnotDecomposition &d = r.analysis.decomposition;

    if (!r.analysis.alexander.valid)
        return QStringLiteral("no-polynomial");

    if (!d.valid)
        return QStringLiteral("no-decomposition");

    if (d.unknot != UnknotProof::None)
        return QStringLiteral("unknot");

    if (d.knottedCount() >= 2)
        return provedName(r.classification).isEmpty() ? QStringLiteral("composite")
                                                      : QStringLiteral("composite-named");

    if (!provedName(r.classification).isEmpty())
        return QStringLiteral("prime-named");

    if (r.classification.startsWith(QLatin1String("A prime")))
        return QStringLiteral("prime-proved");

    return QStringLiteral("probable");
}

int tableTest(int step)
{
    const KnotTable &table = KnotTable::instance();

    std::mutex countMutex;
    std::map<QString, int> counts;
    qint64 slowest = 0;

    parallel(table.size(), step, [&](int i)
    {
        const KnotTableRecord &record = table.at(i);
        const QString display = KnotTable::displayName(record.name);

        const Result r = analyse(asCustomCurve(table.curve(i)));
        const KnotDecomposition &d = r.analysis.decomposition;
        QString kind = category(r);

        // A curve that is not the knot any more (strands passed through
        // each other when it was resampled) is not what is tested here.
        std::map<int, long long> alexander;

        for (int k = 0; k < r.analysis.alexander.coefficients.size(); ++k)
        {
            if (r.analysis.alexander.coefficients.at(k) != 0)
                alexander[r.analysis.alexander.lowestPower + k] = r.analysis.alexander.coefficients.at(k);
        }

        if (r.analysis.alexander.valid && alexander != KnotTable::normalisedAlexander(record))
        {
            put(QStringLiteral("T\t%1\tother-knot\t\t\t%2").arg(display, r.classification));

            std::lock_guard<std::mutex> lock(countMutex);
            ++counts[QStringLiteral("other-knot")];
            return;
        }

        if (d.valid && d.knottedCount() >= 2)
            fail(QStringLiteral("%1 is prime but was cut into %2 knotted pieces: %3")
                     .arg(display).arg(d.knottedCount()).arg(r.classification));

        if (d.valid && d.unknot != UnknotProof::None)
            fail(QStringLiteral("%1 was proved to be the unknot").arg(display));

        const QString proved = provedName(r.classification);

        if (!proved.isEmpty() && proved != display)
            fail(QStringLiteral("%1 was named for certain as %2: %3")
                     .arg(display, proved, r.classification));

        put(QStringLiteral("T\t%1\t%2\t%3\t%4\t%5")
                .arg(display, kind)
                .arg(d.valid ? d.diagramCrossings : -1)
                .arg(r.milliseconds)
                .arg(r.classification));

        std::lock_guard<std::mutex> lock(countMutex);
        ++counts[kind];
        slowest = std::max(slowest, r.milliseconds);
    });

    QStringList summary;

    for (const auto &entry : counts)
        summary << QStringLiteral("%1 %2").arg(entry.first).arg(entry.second);

    put(QStringLiteral("SUMMARY table\t%1\tslowest %2 ms").arg(summary.join(QStringLiteral(", "))).arg(slowest));

    return 0;
}

QVector<Vec3> mirroredCurve(QVector<Vec3> points)
{
    for (Vec3 &point : points)
        point.z = -point.z;

    return points;
}

int joinTest(int count, unsigned seed)
{
    const KnotTable &table = KnotTable::instance();

    // summands with up to 9 crossings
    std::vector<int> pool;

    for (int i = 0; i < table.size(); ++i)
    {
        if (table.at(i).crossings <= 9)
            pool.push_back(i);
    }

    std::mutex countMutex;
    std::map<QString, int> counts;

    parallel(count, 1, [&](int n)
    {
        std::mt19937 random(seed + static_cast<unsigned>(n) * 7919u);

        const int parts = n % 5 == 4 ? 3 : 2;

        std::vector<int> summands;
        std::vector<bool> mirrors;

        for (int k = 0; k < parts; ++k)
        {
            summands.push_back(pool[random() % pool.size()]);
            mirrors.push_back(random() % 2 == 1);
        }

        QVector<Vec3> joined;
        QString error;

        for (int k = 0; k < parts; ++k)
        {
            QVector<Vec3> points =
                buildPreset(Preset::KnotTable, 160, 3, 2, table.at(summands[k]).name).points;

            if (mirrors[k])
                points = mirroredCurve(points);

            if (joined.isEmpty())
            {
                joined = points;
                continue;
            }

            const ConnectedSum sum = buildConnectedSum(joined, points, 0.16, false);

            if (!sum.valid)
            {
                error = sum.error;
                joined.clear();
                break;
            }

            joined = sum.joined;
        }

        // the expected name: the simplest summand first, as identifyKnot writes it
        std::vector<int> sorted = summands;

        std::sort(sorted.begin(), sorted.end(), [&table](int a, int b)
        {
            const int ca = table.at(a).crossings;
            const int cb = table.at(b).crossings;
            return ca != cb ? ca < cb : a < b;
        });

        QStringList names;

        for (const int s : sorted)
            names << KnotTable::displayName(table.at(s).name);

        const QString expected = names.join(QStringLiteral(" # "));

        if (joined.isEmpty())
        {
            put(QStringLiteral("J\t%1\tjoin-failed\t%2").arg(expected, error));
            return;
        }

        const Result r = analyse(asCustomCurve(joined));
        const KnotDecomposition &d = r.analysis.decomposition;
        const QString kind = category(r);
        const QString proved = provedName(r.classification);

        if (!proved.isEmpty() && proved != expected)
            fail(QStringLiteral("%1 was named for certain as %2: %3")
                     .arg(expected, proved, r.classification));

        if (d.valid && d.unknot != UnknotProof::None)
            fail(QStringLiteral("%1 was proved to be the unknot").arg(expected));

        if (d.valid && d.knottedCount() > parts)
            fail(QStringLiteral("%1 was cut into %2 knotted pieces").arg(expected).arg(d.knottedCount()));

        // a granny or square knot: the handedness of the trefoils
        if (parts == 2 && names.at(0) == QStringLiteral("3₁") && names.at(1) == QStringLiteral("3₁"))
        {
            const bool square = mirrors[0] != mirrors[1];

            if (r.classification.startsWith(QLatin1String("The granny")) == square ||
                r.classification.startsWith(QLatin1String("The square")) == !square)
            {
                fail(QStringLiteral("two trefoils (%1): %2")
                         .arg(square ? QStringLiteral("square") : QStringLiteral("granny"),
                              r.classification));
            }
        }

        put(QStringLiteral("J\t%1\t%2\t%3\t%4\t%5")
                .arg(expected, kind)
                .arg(d.valid ? d.knottedCount() : -1)
                .arg(r.milliseconds)
                .arg(r.classification));

        std::lock_guard<std::mutex> lock(countMutex);
        ++counts[kind];
    });

    QStringList summary;

    for (const auto &entry : counts)
        summary << QStringLiteral("%1 %2").arg(entry.first).arg(entry.second);

    put(QStringLiteral("SUMMARY join\t%1").arg(summary.join(QStringLiteral(", "))));

    return 0;
}

int curvesTest(const QString &directory, int count)
{
    parallel(count, 1, [&](int n)
    {
        QFile file(QStringLiteral("%1/%2.xyz").arg(directory).arg(n));

        if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
        {
            put(QStringLiteral("C\t%1\tmissing").arg(n));
            return;
        }

        QVector<Vec3> points;
        QTextStream in(&file);

        while (!in.atEnd())
        {
            const QStringList xyz =
                in.readLine().split(QLatin1Char(' '), Qt::SkipEmptyParts);

            if (xyz.size() == 3)
                points.push_back(Vec3(xyz[0].toDouble(), xyz[1].toDouble(), xyz[2].toDouble()));
        }

        const Result r = analyse(points);
        const KnotDecomposition &d = r.analysis.decomposition;

        put(QStringLiteral("C\t%1\t%2\t%3\t%4\t%5")
                .arg(n)
                .arg(category(r))
                .arg(d.valid ? d.knottedCount() : -1)
                .arg(r.milliseconds)
                .arg(r.classification));
    });

    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);

    const QStringList args = app.arguments();
    const QString mode = args.value(1);

    if (mode == QLatin1String("table"))
        tableTest(std::max(1, args.value(2, QStringLiteral("1")).toInt()));
    else if (mode == QLatin1String("join"))
        joinTest(args.value(2, QStringLiteral("200")).toInt(), args.value(3, QStringLiteral("1")).toUInt());
    else if (mode == QLatin1String("curves"))
        curvesTest(args.value(2), args.value(3).toInt());
    else
    {
        std::printf("prime_test table [step] | join [count] [seed] | curves <dir> <count>\n");
        return 2;
    }

    std::printf("%d failure(s)\n", failures.load());

    return failures.load() == 0 ? 0 : 1;
}
