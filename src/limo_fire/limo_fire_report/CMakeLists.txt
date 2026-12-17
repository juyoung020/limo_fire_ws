cmake_minimum_required(VERSION 3.16)
project(limo_fire_report NONE)

# Rust 웹 서버를 colcon 으로 빌드: ament_cmake 가 cargo 를 부른다 (r2r_minimal_node 의 r2r_cargo 와 같은 방식, colcon 플러그인 없음).
# r2r 는 빌드 때 이 셸의 AMENT_PREFIX_PATH 에서 메시지를 찾으므로 package.xml 의존 패키지가 먼저 빌드·source 돼 있어야 한다.
find_package(ament_cmake REQUIRED)
find_program(CARGO cargo REQUIRED)

# bindgen 의 libclang 이 C 헤더(stdbool.h)를 못 찾는 PC(libclang-common 없음)를 위해 gcc 의 내장 헤더 경로를 넘긴다 — x86·aarch64 같음
execute_process(COMMAND gcc -print-file-name=include OUTPUT_VARIABLE GCC_INC OUTPUT_STRIP_TRAILING_WHITESPACE)

set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/cargo)
set(REPORT_BIN ${CARGO_TARGET_DIR}/colcon/limo_fire_report)
# r2r 0.9.7 build.rs 는 메시지 바인딩을 환경 해시(AMENT_PREFIX_PATH 등) 폴더에 캐시하는데, 캐시를 다시 쓸 때는 메시지별 cfg
# (r2r__rosgraph_msgs__msg__Clock 등)를 내지 않아 get_time_source 가 사라진 채 컴파일이 깨진다 — 환경이 전에 본 판으로 돌아갈 때
# (패키지를 더 빌드·source 했다 뺐다). 캐시 표시(done)를 지워 build.rs 가 다시 돌 때는 늘 새로 만들게 한다 (안 돌면 cargo 캐시라 비용 없음)
# 그 앞에 cmake/r2r_msg_cache.cmake: 메시지 정의(limo_fire_msgs 에 새 메시지 등)나 IDL_PACKAGE_FILTER 가 바뀐 때에만 r2r 바인딩 캐시를 버림
# — 환경 변수는 그대로라 build.rs 가 다시 안 돌아 "cannot find type … in r2r::limo_fire_msgs::msg" 로 깨지던 것. 안 바뀌면 캐시 그대로
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -DCARGO=${CARGO} -DCARGO_TARGET_DIR=${CARGO_TARGET_DIR} -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR} -DPROFILE=colcon
    -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/r2r_msg_cache.cmake
  COMMAND find ${CARGO_TARGET_DIR} -path "*/build/r2r-*/out/*/done" -delete || true
  COMMAND ${CMAKE_COMMAND} -E env
    "CARGO_TARGET_DIR=${CARGO_TARGET_DIR}"
    "BINDGEN_EXTRA_CLANG_ARGS=-I${GCC_INC}"
    ${CARGO} build --profile colcon --locked
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build limo_fire_report"
  USES_TERMINAL)

if(BUILD_TESTING)
  add_test(NAME cargo_test
    COMMAND ${CMAKE_COMMAND} -E env "CARGO_TARGET_DIR=${CARGO_TARGET_DIR}" "BINDGEN_EXTRA_CLANG_ARGS=-I${GCC_INC}"
      ${CARGO} test --profile colcon --locked
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

install(PROGRAMS ${REPORT_BIN} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
