# Localhost tests of the streaming code: the module's sources against a fake libiio (an
# AD9361 that only remembers its settings) and a fake board (iqnetd and the PL in software).
#
#   cmake -S . -B build -DTEZUKA_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build
#   build/test/tezuka_bench     conversion and transmit throughput on one core
enable_language(C)
find_package(Threads REQUIRED)

add_library(fake_board STATIC fake_board.cpp)
target_include_directories(fake_board PUBLIC . PRIVATE ..)
target_link_libraries(fake_board PUBLIC Threads::Threads)

# objects, not an archive: iqnet_core and these files need each other
add_library(tezuka_under_test OBJECT
    ../PlutoSDR_Settings.cpp
    ../PlutoSDR_Streaming.cpp
    ../iqnet/iio_link.cpp
    fake_iio.cpp)
# the fake replaces libad9361 as well
target_compile_definitions(tezuka_under_test PUBLIC HAS_AD9361_IIO)
target_include_directories(tezuka_under_test PUBLIC .. ${SoapySDR_INCLUDE_DIRS})
target_link_libraries(tezuka_under_test PUBLIC ${SoapySDR_LIBRARIES} iqnet_core fake_board)

add_executable(tezuka_test test_streams.cpp)
target_link_libraries(tezuka_test PRIVATE tezuka_under_test)
add_test(NAME tezuka_test COMMAND tezuka_test)

add_executable(tezuka_bench bench.cpp)
target_link_libraries(tezuka_bench PRIVATE tezuka_under_test)

# the board as a process of its own, for tests of the C library and of the layers above it
add_executable(fake_board_server fake_board_server.cpp)
target_link_libraries(fake_board_server PRIVATE fake_board)
# stands in for libiio.so and libad9361.so when the C library loads them at run time
add_library(fake_iio MODULE fake_iio.cpp)
if(TARGET iqnet)
    add_executable(iqnet_c_test iqnet_c_test.c)
    target_link_libraries(iqnet_c_test PRIVATE iqnet)
    add_test(NAME iqnet_c_test COMMAND fake_board_server $<TARGET_FILE:iqnet_c_test>)
    foreach(test py_test py_gso_test)
        # once more with datagrams that a receiver may get in one piece
        set(options --tx-file ${CMAKE_CURRENT_BINARY_DIR}/${test}.iq)
        if(test STREQUAL py_gso_test)
            list(APPEND options --rx-gso)
        endif()
        add_test(NAME iqnet_${test} COMMAND fake_board_server ${options} -- python3
            ${CMAKE_CURRENT_SOURCE_DIR}/test_iqnet.py $<TARGET_FILE:iqnet>
            ${CMAKE_CURRENT_BINARY_DIR}/${test}.iq)
    endforeach()
    set_tests_properties(iqnet_c_test iqnet_py_test iqnet_py_gso_test PROPERTIES ENVIRONMENT
        "IQNET_LIBIIO=$<TARGET_FILE:fake_iio>;IQNET_LIBAD9361=$<TARGET_FILE:fake_iio>")
endif()
