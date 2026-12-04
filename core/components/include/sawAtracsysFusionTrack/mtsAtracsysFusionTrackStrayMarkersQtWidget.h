// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2014-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2014-07-21

#ifndef _mtsAtracsysFusionTrackStrayMarkersQtWidget_h
#define _mtsAtracsysFusionTrackStrayMarkersQtWidget_h

#include <cisstVector/vctForwardDeclarationsQt.h>
#include <cisstMultiTask/mtsComponent.h>
#include <cisstMultiTask/mtsIntervalStatisticsQtWidget.h>

#include <QWidget>
#include <QLabel>

// Always include last
#include <sawAtracsysFusionTrack/sawAtracsysFusionTrackQtExport.h>

class CISST_EXPORT mtsAtracsysFusionTrackStrayMarkersQtWidget : public QWidget, public mtsComponent
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsAtracsysFusionTrackStrayMarkersQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsAtracsysFusionTrackStrayMarkersQtWidget() {}

    void Configure(const std::string & filename = "");
    void Startup(void);
    void Cleanup(void);

protected:
    virtual void closeEvent(QCloseEvent * event);

private slots:
    void timerEvent(QTimerEvent * event);

private:
    //! setup GUI
    void setupUi(void);
    int TimerPeriodInMilliseconds;

protected:
    struct ControllerStruct {
        mtsFunctionRead measured_cp_array;
        mtsFunctionRead period_statistics;
    } Controller;

private:
    // Stray markers
    vctPose3DQtWidget * QVPoses;

    // Timing
    mtsIntervalStatistics IntervalStatistics;
    mtsIntervalStatisticsQtWidget * QMIntervalStatistics;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsAtracsysFusionTrackStrayMarkersQtWidget);

#endif // _mtsAtracsysFusionTrackStrayMarkersQtWidget_h
