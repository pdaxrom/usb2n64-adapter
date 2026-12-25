if(NOT DEFINED SRC_DIR OR NOT DEFINED OUT_FILE)
    message(FATAL_ERROR "SRC_DIR and OUT_FILE must be defined")
endif()

set(FW_GIT_HASH "0x00000000u")
set(FW_GIT_DIRTY "0")

find_package(Git QUIET)
if(GIT_FOUND AND EXISTS "${SRC_DIR}/.git")
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" rev-parse --short=8 HEAD
        WORKING_DIRECTORY "${SRC_DIR}"
        RESULT_VARIABLE _git_hash_rc
        OUTPUT_VARIABLE _git_hash_out
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    string(LENGTH "${_git_hash_out}" _git_hash_len)
    if(_git_hash_rc EQUAL 0 AND _git_hash_len GREATER 0 AND _git_hash_len LESS_EQUAL 8 AND _git_hash_out MATCHES "^[0-9a-fA-F]+$")
        set(FW_GIT_HASH "0x${_git_hash_out}u")
    endif()

    execute_process(
        COMMAND "${GIT_EXECUTABLE}" diff --quiet HEAD
        WORKING_DIRECTORY "${SRC_DIR}"
        RESULT_VARIABLE _git_dirty_rc
        ERROR_QUIET
    )
    if(NOT _git_dirty_rc EQUAL 0)
        set(FW_GIT_DIRTY "1")
    endif()
endif()

set(_header_content "#ifndef _GIT_VERSION_H_
#define _GIT_VERSION_H_

#define FW_GIT_HASH  ${FW_GIT_HASH}
#define FW_GIT_DIRTY ${FW_GIT_DIRTY}

#endif /* _GIT_VERSION_H_ */
")

set(_write_file TRUE)
if(EXISTS "${OUT_FILE}")
    file(READ "${OUT_FILE}" _existing_content)
    if(_existing_content STREQUAL _header_content)
        set(_write_file FALSE)
    endif()
endif()

if(_write_file)
    get_filename_component(_out_dir "${OUT_FILE}" DIRECTORY)
    file(MAKE_DIRECTORY "${_out_dir}")
    file(WRITE "${OUT_FILE}" "${_header_content}")
endif()
