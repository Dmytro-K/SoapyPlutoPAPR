# Localhost tests of the streaming code: the module's sources against a fake libiio (an
# AD9361 that only remembers its settings) and a fake board (iqnetd and the PL in software).
#
#   cmake -S . -B build -DTEZUKA_BUILD_TESTS=ON && cmake --build build && ctest --test-dir build
#   build/test/tezuka_bench     conversion and transmit throughput on one core
enable_language(C)
find_package(Threads REQUIRED)

if(WIN32)
    add_compile_definitions(_USE_MATH_DEFINES)  # M_PI
endif()

add_library(fake_board STATIC fake_board.cpp sockets.cpp)
target_include_directories(fake_board PUBLIC . PRIVATE ..)
target_link_libraries(fake_board PUBLIC Threads::Threads)
if(WIN32)
    target_link_libraries(fake_board PUBLIC ws2_32)
endif()

# objects, not an archive: iqnet_core and these files need each other
add_library(tezuka_under_test OBJECT
    ../PlutoSDR_Registration.cpp
    ../PlutoSDR_Settings.cpp
    ../PlutoSDR_Streaming.cpp
    ../iqnet/iio_link.cpp
    fake_iio.cpp)
# no search for real USB devices
target_compile_options(tezuka_under_test PRIVATE $<$<NOT:$<BOOL:${MSVC}>>:-UHAS_LIBUSB1>)
# the fake replaces libad9361 as well
target_compile_definitions(tezuka_under_test PUBLIC HAS_AD9361_IIO)
if(WIN32)
    # functions of this program, not of a DLL. ad9361.h has no other switch for that
    target_compile_definitions(tezuka_under_test PUBLIC LIBIIO_STATIC LIBAD9361_EXPORTS)
endif()
target_include_directories(tezuka_under_test PUBLIC .. ${SoapySDR_INCLUDE_DIRS})
target_link_libraries(tezuka_under_test PUBLIC ${SoapySDR_LIBRARIES} iqnet_core fake_board)

add_executable(tezuka_test test_streams.cpp)
target_link_libraries(tezuka_test PRIVATE tezuka_under_test)
add_test(NAME tezuka_test COMMAND tezuka_test)

# The network code alone. Its own copy of udp.cpp calls functions of the test instead of libuv,
# which count and cause faults.
add_executable(iqnet_net_test test_net.cpp ../iqnet/udp.cpp)
set_source_files_properties(../iqnet/udp.cpp PROPERTIES COMPILE_DEFINITIONS
    "uv_udp_try_send=test_try_send;uv_udp_recv_start=test_recv_start")
target_link_libraries(iqnet_net_test PRIVATE iqnet_core fake_board iqnet_uv)
add_test(NAME iqnet_net_test COMMAND iqnet_net_test)

add_executable(tezuka_bench bench.cpp)
target_link_libraries(tezuka_bench PRIVATE tezuka_under_test)

# the board as a process of its own, for tests of the C library and of the layers above it
add_executable(fake_board_server fake_board_server.cpp)
target_link_libraries(fake_board_server PRIVATE fake_board)
if(WIN32)
    target_link_libraries(fake_board_server PRIVATE iqnet_uv)
endif()
# stands in for libiio.so and libad9361.so when the C library loads them at run time
add_library(fake_iio MODULE fake_iio.cpp)
if(WIN32)
    target_compile_definitions(fake_iio PRIVATE LIBIIO_EXPORTS LIBAD9361_EXPORTS)
endif()

# not a test: how fast this computer is, and what its network code can do
add_executable(iqnet_net_probe net_probe.cpp)
target_link_libraries(iqnet_net_probe PRIVATE iqnet_core fake_board iqnet_uv)
if(WIN32)
    target_link_libraries(iqnet_net_probe PRIVATE winmm)
endif()

if(TARGET iqnet)
    add_executable(iqnet_c_test iqnet_c_test.c)
    target_link_libraries(iqnet_c_test PRIVATE iqnet)
    if(WIN32)  # there is no rpath
        add_custom_command(TARGET iqnet_c_test POST_BUILD COMMAND ${CMAKE_COMMAND} -E
            copy_if_different $<TARGET_FILE:iqnet> $<TARGET_FILE_DIR:iqnet_c_test>)
    endif()
    add_test(NAME iqnet_c_test COMMAND fake_board_server $<TARGET_FILE:iqnet_c_test>)
    set(tests iqnet_c_test)
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_FOUND AND NOT CMAKE_CROSSCOMPILING)
        foreach(test py_test py_gso_test)
            # once more with datagrams that a receiver may get in one piece
            set(options --tx-file ${CMAKE_CURRENT_BINARY_DIR}/${test}.iq)
            if(test STREQUAL py_gso_test)
                list(APPEND options --rx-gso)
            endif()
            add_test(NAME iqnet_${test} COMMAND fake_board_server ${options} --
                ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_iqnet.py
                $<TARGET_FILE:iqnet> ${CMAKE_CURRENT_BINARY_DIR}/${test}.iq)
            list(APPEND tests iqnet_${test})
        endforeach()
    else()
        message(STATUS "Tests without Python: none was found that can load the library")
    endif()
    set_tests_properties(${tests} PROPERTIES SKIP_RETURN_CODE 77 ENVIRONMENT
        "IQNET_LIBIIO=$<TARGET_FILE:fake_iio>;IQNET_LIBAD9361=$<TARGET_FILE:fake_iio>")
endif()
