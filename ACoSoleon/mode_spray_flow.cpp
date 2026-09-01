#include "Soleon.h"


ModeCtrlSprayFlow::ModeCtrlSprayFlow(void):
    _pid_flow_right(SO_FLOW_RATE_RP_P, SO_FLOW_RATE_RP_I, SO_FLOW_RATE_RP_D, SO_FLOW_RATE_RP_FF, SO_FLOW_RATE_RP_IMAX, SO_FLOW_RATE_RP_FILT_T_HZ, SO_FLOW_RATE_RP_FILT_E_HZ, SO_FLOW_RATE_RP_FILT_D_HZ),
    _pid_flow_left(SO_FLOW_RATE_RP_P, SO_FLOW_RATE_RP_I, SO_FLOW_RATE_RP_D, SO_FLOW_RATE_RP_FF, SO_FLOW_RATE_RP_IMAX, SO_FLOW_RATE_RP_FILT_T_HZ, SO_FLOW_RATE_RP_FILT_E_HZ, SO_FLOW_RATE_RP_FILT_D_HZ)
{
    configurePid(&_pid_flow_right);
    configurePid(&_pid_flow_left);
}


// Controller disabled - initialise the disabled controller mode
bool ModeCtrlSprayFlow::init()
{
    gcs().send_text(MAV_SEVERITY_INFO, "SoCtrlMode init: <%s>", name()); //-- the activation routine send similar message
    should_be_spraying = false;
    _fill_level = g2.so_scale.get_measure(0);
    offset_trim_proz = 0;
    _mode_booting = true;
    _time_stamp  = AP_HAL::millis();

    //--- update PID-configuration from stored data (only on Reset) 
    updateFromParameters();
    configurePid(&_pid_flow_right);
    configurePid(&_pid_flow_left);

    //---- Reset controller ----
    _pid_flow_right.reset_I();
    _pid_flow_left.reset_I();
    _pid_flow_right.reset_filter();
    _pid_flow_left.reset_filter();

    //---- set servo range to work with pid controllers ----
    SRV_Channels::set_range(SRV_Channel::k_sprayer_pump_r, SRV_RANGE);
    SRV_Channels::set_range(SRV_Channel::k_sprayer_pump_l, SRV_RANGE);
    out_r = 0;
    out_l = 0;

    copter_hud.rx_time = _time_stamp;  //-- to initialize the HudMonitor not to fire too early request for VFR_HUD-messages
    is_saturated_l = false;
    is_saturated_r = false;

    return true;
}

// Flow Controller 
void ModeCtrlSprayFlow::run()
{
    float desiredFlow;

    // exit immediately if the pump function has not been set-up for any servo
    if (!SRV_Channels::function_assigned(SRV_Channel::k_sprayer_pump_r)) {
        return;
    }

    //-- show the boot sequence
    if (_mode_booting) {
        _mode_booting = bootsequence();
        return;
    }

    _mp_cmd_act = _mp_cmd;                          //-- get the active command from missionplan (_mp_cmd)  
    overrideBySwitch(_mp_cmd_act, _mp_status);      //-- remote controller switch can force to run/stop the pump 
    updateSprayerValveRelays(_mp_cmd_act);          //-- update the Relay 

    // --- desiredflow is half of the currently requested flow in ml/min; limited to parameter SO_SPRAYRATE_MIN value
    if (_target_flow < ctrl_min_flow)  desiredFlow = ctrl_min_flow*500.0f;
    else                               desiredFlow = _target_flow*500.0f;                                

    //--- process the flow controllers: right pump ---
    if ((_mp_cmd_act & MASK_CMD_PUMP_RIGHT) == 0)  
    { //-- stop the controller; anti windUp
        _pid_flow_right.reset_I();
        _pid_flow_right.reset_filter();
        _ppm_pump_r = 0;
        is_saturated_r = false;
        out_r = 0.0f;
    }
    else
    {
        out_r = _pid_flow_right.update_all(desiredFlow, SO::flow_sens()->getFlowRight() , dt, is_saturated_r);
        is_saturated_r = (out_r < 0.0f || out_r > SRV_RANGE);     //- Anti-Windup
        out_r += _pid_flow_right.get_ff();              //-- takes ff into consideration
        _ppm_pump_r = constrain_float(out_r, 0.0f, SRV_RANGE);
    }

    //--- process the flow controllers: left pump ---
    if ((_mp_cmd_act & MASK_CMD_PUMP_LEFT) == 0)  
    { //-- stop the controller; anti windUp
        _pid_flow_left.reset_I();
        _pid_flow_left.reset_filter();
        _ppm_pump_l = 0;
        is_saturated_l = false;
        out_l = 0.0f;
    }
    else
    {
        out_l = _pid_flow_left.update_all(desiredFlow, SO::flow_sens()->getFlowLeft() , dt, is_saturated_l);
        is_saturated_l = (out_l < 0.0f || out_l > SRV_RANGE);     //- Anti-Windup
        out_l += _pid_flow_left.get_ff();
        _ppm_pump_l = constrain_float(out_l, 0.0f, SRV_RANGE);
    }

    //-- update the Pump PPM signals
    SRV_Channels::set_output_scaled(SRV_Channel::k_sprayer_pump_r, _ppm_pump_r);
    SRV_Channels::set_output_scaled(SRV_Channel::k_sprayer_pump_l, _ppm_pump_l);


    //--- update status informations
    updateSprayerStatus(_mp_cmd_act, _mp_status);
    
    //--- update the filllevel
    _fill_level = g2.so_scale.get_measure(0); 

    if (is_spraying()) _mp_sprayrate = _target_flow; 
    else               _mp_sprayrate = 0;

    if (AP::logger().should_log(_log_bit_mask)) logFlowCtrl(desiredFlow);
}


void ModeCtrlSprayFlow::logFlowCtrl(float desiredFlow)
{
    AP::logger().Write("_MOD", "TimeUS,desFlow,flow_r,out_r,ppm_r,flow_l,out_l,ppm_l", "Qfffffff",
        AP_HAL::micros64(),
        (double)desiredFlow,
        (double)SO::flow_sens()->getFlowRight(),
        (double)out_r,
        (double)_ppm_pump_r,
        (double)SO::flow_sens()->getFlowLeft(),
        (double)out_l,
        (double)_ppm_pump_l
        );

}

void ModeCtrlSprayFlow::updateCopterHudData(float air_speed)
{
    copter_hud.rx_time = millis();
    copter_hud.air_speed = air_speed;
    copter_hud.rx_cnt++;
    
    updateCalcFlow(air_speed);
};


bool ModeCtrlSprayFlow::is_spraying()
{
    return ((_ppm_pump_l > 0) || ((_ppm_pump_r > 0)));
}

void ModeCtrlSprayFlow::configurePid(AC_PID *ptPid)
{
    ptPid->kP(ctrl_p);
    ptPid->kD(ctrl_d);
    ptPid->kI(ctrl_i);
    ptPid->imax(ctrl_imax);
    ptPid->ff(ctrl_ff);
    ptPid->filt_D_hz(ctrl_filt_d);
    ptPid->filt_E_hz(ctrl_filt_e);
    ptPid->filt_T_hz(ctrl_filt_t);
}

void ModeCtrlSprayFlow::updateFromParameters(void)
{
    ctrl_p = g2.user_parameters.get_ctrl_p(); 
    ctrl_d = g2.user_parameters.get_ctrl_d();
    ctrl_i = g2.user_parameters.get_ctrl_i();
    ctrl_imax = g2.user_parameters.get_ctrl_imax();
    ctrl_ff = g2.user_parameters.get_ctrl_ff(); 
    ctrl_filt_d = g2.user_parameters.get_ctrl_filt_d();
    ctrl_filt_e = g2.user_parameters.get_ctrl_filt_e();
    ctrl_filt_t = g2.user_parameters.get_ctrl_filt_t(); 

    ctrl_min_flow = g2.user_parameters.get_ctrl_min_flow();;

}

/**
 * @brief 
 * Monitor if essential VFR_HUD update from ArduPilot is alive!
 * Requests the VFR_HUD message from ArduPilot at a 10 Hz frequency if missing
 * 
 * This function shall be called in background - every 1Sec is enough;
 */
void ModeCtrlSprayFlow::HudMonitor(void)
{
    uint32_t now = AP_HAL::millis();

    if (mode_number() != Number::CTRL_SPRAY_FLOW ) return;      //- only CTRL_SPRAY_FLOW mode needs the VFR_HUD data 
    if ((now - copter_hud.rx_time) < 2000) return;              //- HUD update seems OK so far

    copter_hud.rx_time = now;

    //--- VFR_HUD message missing for 2Sec --> let ask Ardupilot to send it!
    mavlink_msg_command_long_send(
        MAVLINK_COMM_1,               // MAVLink channel 1 (corresponds to ArduPilot SERIAL1)
        1,                            // target_system: ArduPilot system ID (default is 1)
        1,                            // target_component: ArduPilot core component ID (default is 1)
        MAV_CMD_SET_MESSAGE_INTERVAL, // Command ID 511 to change message stream rates
        0,                            // confirmation: 0 for the first transmission attempt
        MAVLINK_MSG_ID_VFR_HUD,       // param1: Target message ID (74 for VFR_HUD)
        100000.0f,                    // param2: Interval in microseconds (100000 us = 100 ms = 10 Hz)
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f  // param3 - param7: Unused parameters, must be set to 0.0f
    );
}