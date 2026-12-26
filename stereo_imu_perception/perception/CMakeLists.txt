if(BUILD_TESTS)
    find_package(Threads REQUIRED)
    add_executable(test_infer_pipeline tests/test_infer_pipeline.cpp)
    target_include_directories(test_infer_pipeline PRIVATE include)
    target_link_libraries(test_infer_pipeline PRIVATE Threads::Threads)
    target_compile_options(test_infer_pipeline PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wshadow
        -Wconversion
    )
    add_test(NAME test_infer_pipeline COMMAND test_infer_pipeline)
endif()
