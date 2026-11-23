cmake_minimum_required(VERSION 3.16)
project(limo_fire_viewer NONE)

# Rust 뷰어를 colcon 으로 빌드: ament_cmake 가 cargo 를 부른다 (r2r_minimal_node 의 r2r_cargo 와 같은 방식, colcon 플러그인 없음).
# r2r 는 빌드 때 이 셸의 AMENT_PREFIX_PATH 에서 메시지를 찾으므로 package.xml 의존 패키지가 먼저 빌드·source 돼 있어야 한다.
find_package(ament_cmake REQUIRED)
find_program(CARGO cargo REQUIRED)

# bindgen 의 libclang 이 C 헤더(stdbool.h)를 못 찾는 PC(libclang-common 없음)를 위해 gcc 의 내장 헤더 경로를 넘긴다 — x86·aarch64 같음
execute_process(COMMAND gcc -print-file-name=include OUTPUT_VARIABLE GCC_INC OUTPUT_STRIP_TRAILING_WHITESPACE)

set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/cargo)
set(VIEWER_BIN ${CARGO_TARGET_DIR}/colcon/limo_fire_viewer)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env
    "CARGO_TARGET_DIR=${CARGO_TARGET_DIR}"
    "BINDGEN_EXTRA_CLANG_ARGS=-I${GCC_INC}"
    ${CARGO} build --profile colcon --locked
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build limo_fire_viewer"
  USES_TERMINAL)

if(BUILD_TESTING)
  add_test(NAME cargo_test
    COMMAND ${CMAKE_COMMAND} -E env "CARGO_TARGET_DIR=${CARGO_TARGET_DIR}" "BINDGEN_EXTRA_CLANG_ARGS=-I${GCC_INC}"
      ${CARGO} test --profile colcon --locked
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

install(PROGRAMS ${VIEWER_BIN} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
