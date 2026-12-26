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
