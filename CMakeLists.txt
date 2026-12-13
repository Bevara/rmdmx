cmake_minimum_required(VERSION 3.7)
project(Filters)

include(filters.cmake)

add_definitions(-fpic)

SET(RMDMX_SRC
        ${CMAKE_CURRENT_SOURCE_DIR}/dmx_rm.c
)

SET(RMDMX_INC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_filter(rmdmx
        "${RMDMX_SRC}"
        ""
        []
        ""
        "${RMDMX_INC}"
        ""
        "1")
