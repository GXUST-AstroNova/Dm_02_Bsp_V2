#include "Application.h"
#include "fdcan.h"
#include "hfdcan_bsp.h"
#include "vofa.h"
#include "dm_models.hpp"
#include "m3508.hpp"
#include "pid.hpp"
#include "referee_service.hpp"

namespace Application {
    Vofa Debug(&huart1);
    Dm4340 Test(&hfdcan2,0x10,0x20);
    M3508 Test2(&hfdcan1,1);
    referee::RefereeService Referee(
        referee::bindPort<huart8, referee::LinkMode::Standard>());
    PositionalPID Pid(2.70633115413388f,
                      23.543395974493f,
                      0.0317760653810761f,
                      6000.0f,
                      0.001f,
                      16384.0f
                      );
    uint32_t loop_count = 0;
}

void Application_Init() {
    //can总线初始化
    can_bus::start(&hfdcan1);
    can_bus::start(&hfdcan2);
    can_bus::start(&hfdcan3);
    Application::Test.init(DmCanMode::BusDefault);
    Application::Test.enable();
    if (!Application::Test2.init()) Error_Handler();
    if (!Application::Referee.init()) Error_Handler();
    Application::Debug.add(&Application::Pid.measurement_);
    Application::Debug.add(&Application::Pid.target_);
    Application::Debug.add(&Application::Pid.output_);
}

void Application_Loop() {
    if(Application::loop_count<5000){
        
    }else if(Application::loop_count==5000){
        Application::Pid.Calculate(5000.0f, Application::Test2.feedback().speed_rpm);
        Application::loop_count+=10;
    }
}

void Application_Timer_Callback(TIM_HandleTypeDef *htim) {
    (void)htim;
    if(htim->Instance == TIM7) {
        //1khz
        const auto Feedback = Application::Test2.feedback();
        if (Feedback.valid) {
            Application::Test2.setCurrentRaw(Application::Pid.Calculate( Feedback.speed_rpm));
        }
        Application::Debug.send();
        DmMotor::sendAll();
        DjiMotorGroup::sendAll();
        if(Application::loop_count < 5000) {
            Application::loop_count++;
        }
    }
}
