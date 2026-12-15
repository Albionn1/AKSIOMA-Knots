cmake_minimum_required(VERSION 3.21)
project(prime_test LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(Qt6 REQUIRED COMPONENTS Core Gui)
set(SRC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
include(${SRC}/tools/engine.cmake)
add_executable(prime_test prime_test.cpp
    ${SRC}/knotmath.cpp ${SRC}/knottable.cpp ${SRC}/knotdiagram.cpp ${SRC}/knotreidemeister.cpp
    ${SRC}/knotpractice.cpp ${SRC}/knotseifert.cpp ${SRC}/knotfilm.cpp ${SRC}/knotjoin.cpp)
target_include_directories(prime_test PRIVATE ${SRC})
target_compile_options(prime_test PRIVATE -O2 -Wall -Wextra)
qt_add_resources(prime_test "knottable" PREFIX "/" BIG_RESOURCES BASE ${SRC} FILES ${SRC}/data/knottable.dat)
target_link_libraries(prime_test PRIVATE Aksioma::Core Qt6::Core Qt6::Gui)
