target_sources(${CMAKE_PROJECT_NAME} PRIVATE GimbalDebug.cpp ControlTask.cpp SbusApp.cpp)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR})
