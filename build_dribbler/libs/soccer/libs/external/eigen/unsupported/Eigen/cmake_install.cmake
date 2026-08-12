# Install script for directory: /home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "TRUE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/opt/st/stm32cubeclt_1.21.0/GNU-tools-for-STM32/bin/arm-none-eabi-objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Devel" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/eigen3/unsupported/Eigen" TYPE FILE FILES
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/AdolcForward"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/AlignedVector3"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/ArpackSupport"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/AutoDiff"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/BVH"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/EulerAngles"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/FFT"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/GPU"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/IterativeSolvers"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/KroneckerProduct"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/LevenbergMarquardt"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/MatrixFunctions"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/MPRealSupport"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/NNLS"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/NonLinearOptimization"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/NumericalDiff"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/OpenGLSupport"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/Polynomials"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/SparseExtra"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/SpecialFunctions"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/Splines"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/Tensor"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/TensorSymmetry"
    "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/ThreadPool"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Devel" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/eigen3/unsupported/Eigen" TYPE DIRECTORY FILES "/home/musab-farooq/Desktop/robocup/embedded/libs/soccer/libs/external/eigen/unsupported/Eigen/src" FILES_MATCHING REGEX "/[^/]*\\.h$")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("/home/musab-farooq/Desktop/robocup/embedded/build_dribbler/libs/soccer/libs/external/eigen/unsupported/Eigen/CXX11/cmake_install.cmake")
endif()

