cmake_minimum_required(VERSION 3.23)

project(simlab)

add_executable(lab)

target_sources(lab
  PRIVATE
    simcore/main.cpp
  )

add_library(simulator)

target_sources(simulator 
  PRIVATE
    simcore/Simulator.cpp

  PUBLIC
    FILE_SET HEADERS
    BASE_DIRS
      simcore
    FILES
      simcore/Simulator.h
      simcore/Structures.h

)
