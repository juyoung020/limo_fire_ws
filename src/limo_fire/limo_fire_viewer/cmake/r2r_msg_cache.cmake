# r2r 메시지 바인딩 캐시를 메시지가 바뀐 때에만 버린다 (CMakeLists.txt 가 cargo build 앞에 cmake -P 로 부름).
#
# 왜: r2r 0.9.7 의 build.rs(r2r_msg_gen · r2r)는 환경 변수(AMENT_PREFIX_PATH · IDL_PACKAGE_FILTER 등)가 바뀔 때만 다시 돈다
# (cargo:rerun-if-env-changed). limo_fire_msgs 에 메시지·서비스를 더해도 그 변수들은 그대로라 cargo 가 옛 바인딩을 그대로 쓰고,
# 뷰어가 "cannot find type … in r2r::limo_fire_msgs::msg" 로 깨졌다 — 손으로 cargo clean -p r2r_msg_gen -p r2r 을 해야 했음.
# 또 cargo 1.75 는 .cargo/config.toml [env] 의 IDL_PACKAGE_FILTER 가 바뀐 것도 못 알아챈다.
#
# 어떻게: IDL_PACKAGE_FILTER 의 패키지마다 지금 환경(AMENT_PREFIX_PATH)에 깔린 인터페이스 파일(.msg · .srv · .action · .idl)과
# 목록(ament 색인) 내용을 해시해 한 값으로 만들고, 지난 빌드의 값(<cargo 폴더>/r2r_msgs.sha256)과 다를 때에만 두 크레이트를 지운다.
# 같으면 아무것도 안 한다 (cargo 캐시 그대로 — 해시 계산은 파일 약 400 개, 0.1 s 아래).
#
# 인자: -DCARGO=<cargo> -DCARGO_TARGET_DIR=<폴더> -DSOURCE_DIR=<이 패키지> -DPROFILE=<cargo 프로파일>

foreach(v CARGO CARGO_TARGET_DIR SOURCE_DIR PROFILE)
  if(NOT DEFINED ${v})
    message(FATAL_ERROR "r2r_msg_cache.cmake: -D${v} 가 없음")
  endif()
endforeach()

file(READ "${SOURCE_DIR}/.cargo/config.toml" config_toml)
if(NOT config_toml MATCHES "IDL_PACKAGE_FILTER[ \t]*=[ \t]*\"([^\"]*)\"")
  message(FATAL_ERROR "r2r_msg_cache.cmake: .cargo/config.toml 에 IDL_PACKAGE_FILTER 가 없음")
endif()
set(filter "${CMAKE_MATCH_1}")
string(REPLACE ";" "\\;" filter_text "${filter}")
set(packages ${filter})
list(SORT packages)

string(REPLACE ":" ";" prefixes "$ENV{AMENT_PREFIX_PATH}")
set(text "filter=${filter_text}\n")
foreach(pkg IN LISTS packages)
  set(found FALSE)
  foreach(prefix IN LISTS prefixes)
    set(index "${prefix}/share/ament_index/resource_index/rosidl_interfaces/${pkg}")
    if(EXISTS "${index}")
      set(found TRUE)
      file(SHA256 "${index}" h)
      string(APPEND text "${pkg} index ${h}\n")
      file(GLOB files
        "${prefix}/share/${pkg}/msg/*.msg" "${prefix}/share/${pkg}/msg/*.idl"
        "${prefix}/share/${pkg}/srv/*.srv" "${prefix}/share/${pkg}/srv/*.idl"
        "${prefix}/share/${pkg}/action/*.action" "${prefix}/share/${pkg}/action/*.idl")
      list(SORT files)
      foreach(f IN LISTS files)
        file(SHA256 "${f}" h)
        file(RELATIVE_PATH rel "${prefix}/share" "${f}")
        string(APPEND text "${rel} ${h}\n")
      endforeach()
      break()   # r2r 도 AMENT_PREFIX_PATH 앞쪽 것을 씀
    endif()
  endforeach()
  if(NOT found)
    string(APPEND text "${pkg} missing\n")
  endif()
endforeach()
string(SHA256 now "${text}")

set(stamp "${CARGO_TARGET_DIR}/r2r_msgs.sha256")
set(before "")
if(EXISTS "${stamp}")
  file(READ "${stamp}" before)
  string(STRIP "${before}" before)
endif()
if(before STREQUAL now)
  return()
endif()

# 처음 빌드(cargo 폴더가 아직 없음)는 지울 것이 없다. 표시 파일만 없고 폴더가 있으면(이 스크립트가 생기기 전 빌드) 상태를 모르니 지운다
if(IS_DIRECTORY "${CARGO_TARGET_DIR}/${PROFILE}")
  if(before STREQUAL "")
    message(STATUS "r2r 메시지 바인딩: 지난 빌드의 메시지 해시가 없음 — r2r_msg_gen · r2r 캐시를 버리고 다시 만든다")
  else()
    message(STATUS "r2r 메시지 바인딩: 메시지(또는 IDL_PACKAGE_FILTER)가 바뀜 — r2r_msg_gen · r2r 캐시를 버리고 다시 만든다")
  endif()
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env "CARGO_TARGET_DIR=${CARGO_TARGET_DIR}"
      ${CARGO} clean --profile ${PROFILE} --locked -p r2r_msg_gen -p r2r
    WORKING_DIRECTORY "${SOURCE_DIR}"
    RESULT_VARIABLE rc)
  if(NOT rc EQUAL 0)
    message(FATAL_ERROR "r2r_msg_cache.cmake: cargo clean 실패 (${rc})")
  endif()
endif()
file(MAKE_DIRECTORY "${CARGO_TARGET_DIR}")
file(WRITE "${stamp}" "${now}\n")
