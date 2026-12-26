find_package(Threads REQUIRED)

add_executable(w01_capture src/w01_capture.cpp)
target_include_directories(w01_capture PRIVATE include)
target_link_libraries(w01_capture PRIVATE Threads::Threads)
target_compile_options(w01_capture PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
)

add_executable(w03_dual_capture src/w03_dual_capture.cpp)
target_include_directories(w03_dual_capture PRIVATE include)
target_link_libraries(w03_dual_capture PRIVATE Threads::Threads)
target_compile_options(w03_dual_capture PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
)

if(BUILD_TESTS)
    add_executable(test_buffer_manager tests/test_buffer_manager.cpp)
    target_include_directories(test_buffer_manager PRIVATE include)
    target_link_libraries(test_buffer_manager PRIVATE Threads::Threads)
    target_compile_options(test_buffer_manager PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wshadow
        -Wconversion
    )
    add_test(NAME test_buffer_manager COMMAND test_buffer_manager)
endif()
