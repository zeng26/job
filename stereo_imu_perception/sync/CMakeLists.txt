add_executable(w04_pair_replay src/w04_pair_replay.cpp)
target_include_directories(w04_pair_replay PRIVATE include)
target_compile_options(w04_pair_replay PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
)

if(BUILD_TESTS)
    add_executable(test_frame_pairer tests/test_frame_pairer.cpp)
    target_include_directories(test_frame_pairer PRIVATE include)
    target_compile_options(test_frame_pairer PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wshadow
        -Wconversion
    )
    add_test(NAME test_frame_pairer COMMAND test_frame_pairer)
endif()
