target_sources(${CMAKE_PROJECT_NAME} PRIVATE GimbalDebug.cpp Cmd_Down_Stream.cpp SbusApp.cpp)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR})
