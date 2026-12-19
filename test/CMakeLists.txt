# Localhost tests of the streaming code: the module's sources against a fake libiio (an
# AD9361 that only remembers its settings) and a fake board (iqnetd and the PL in software).
#
#   cmake -S . -B build -DTEZUKA_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build
#   build/test/tezuka_bench     conversion and transmit throughput on one core
find_package(Threads REQUIRED)

add_library(tezuka_under_test STATIC
    ../PlutoSDR_Settings.cpp
    ../PlutoSDR_Streaming.cpp
    ../PlutoSDR_Convert.cpp
    ../PlutoSDR_IqNet.cpp
    ../PlutoSDR_IqNetTx.cpp
    fake_board.cpp
    fake_iio.cpp)
# the fake replaces libad9361 as well
target_compile_definitions(tezuka_under_test PUBLIC HAS_AD9361_IIO)
target_include_directories(tezuka_under_test PUBLIC .. ${SoapySDR_INCLUDE_DIRS})
target_link_libraries(tezuka_under_test PUBLIC ${SoapySDR_LIBRARIES} Threads::Threads)

add_executable(tezuka_test test_streams.cpp)
target_link_libraries(tezuka_test PRIVATE tezuka_under_test)
add_test(NAME tezuka_test COMMAND tezuka_test)

add_executable(tezuka_bench bench.cpp)
target_link_libraries(tezuka_bench PRIVATE tezuka_under_test)
