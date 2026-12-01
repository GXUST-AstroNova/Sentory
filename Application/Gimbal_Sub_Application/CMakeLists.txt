target_sources(${CMAKE_PROJECT_NAME} PRIVATE GimbalDebug.cpp ControlTask.cpp SbusApp.cpp)
if(GIMBAL_IMU_CALIBRATION)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ImuCalibrationApp.cpp)
endif()
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR})
