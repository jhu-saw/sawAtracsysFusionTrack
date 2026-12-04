# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2014-2020 Johns Hopkins University

set (REQUIRED_CISST_LIBRARIES
     cisstCommon
     cisstVector
     cisstVectorQt
     cisstOSAbstraction
     cisstMultiTask
     cisstMultiTaskQt
     cisstParameterTypes
     cisstParameterTypesQt
     )

# cisst
find_package (cisst REQUIRED ${REQUIRED_CISST_LIBRARIES})

if (cisst_FOUND)

  # cisst
  include (${CISST_USE_FILE})

  # for Qt generated header files
  include_directories (${CMAKE_CURRENT_BINARY_DIR})
  if (CISST_HAS_QT4)
    qt4_wrap_cpp (SAW_ATRACSYS_FUSION_TRACK_QT_WRAP_CPP
                  ${sawAtracsysFusionTrack_HEADER_DIR}/mtsAtracsysFusionTrackStrayMarkersQtWidget.h
                  ${sawAtracsysFusionTrack_HEADER_DIR}/mtsAtracsysFusionTrackToolsQtWidget.h)
  else (CISST_HAS_QT4)
    set (CMAKE_AUTOMOC ON)
  endif (CISST_HAS_QT4)

  add_library (sawAtracsysFusionTrackQt
               ${sawAtracsysFusionTrack_HEADER_DIR}/mtsAtracsysFusionTrackStrayMarkersQtWidget.h
               ${sawAtracsysFusionTrack_HEADER_DIR}/mtsAtracsysFusionTrackToolsQtWidget.h
               ${sawAtracsysFusionTrack_HEADER_DIR}/sawAtracsysFusionTrackQtExport.h
               mtsAtracsysFusionTrackStrayMarkersQtWidget.cpp
               mtsAtracsysFusionTrackToolsQtWidget.cpp
               ${SAW_ATRACSYS_FUSION_TRACK_QT_WRAP_CPP})
  set_property (TARGET sawAtracsysFusionTrackQt PROPERTY FOLDER "sawAtracsysFusionTrack")
  target_link_libraries (sawAtracsysFusionTrackQt ${cisst_LIBRARIES})

else (cisst_FOUND)
  message ("Information: code will not be compiled, it requires ${REQUIRED_CISST_LIBRARIES}")
endif (cisst_FOUND)
