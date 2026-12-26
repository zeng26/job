add_executable(w04_pair_replay src/w04_pair_replay.cpp)
target_include_directories(w04_pair_replay PRIVATE include)
target_compile_options(w04_pair_replay PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
)

add_executable(w08_clock_replay src/w08_clock_replay.cpp)
target_include_directories(w08_clock_replay PRIVATE include)
target_compile_options(w08_clock_replay PRIVATE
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

    add_executable(test_clock_mapper tests/test_clock_mapper.cpp)
    target_include_directories(test_clock_mapper PRIVATE include)
    target_compile_options(test_clock_mapper PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wshadow
        -Wconversion
    )
    add_test(NAME test_clock_mapper COMMAND test_clock_mapper)
endif()
