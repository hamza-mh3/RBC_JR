/*
 * odrv.c
 *
 *  Created on: Apr 23, 2026
 *      Author: Hamza Mahmoud
 *
 */
#include "odrv.h"
#include <stdint.h>

//enum type
//union strcut

uint32_t cmd;


void odrv_init(ODRV_t* odrv,CAN_HandleTypeDef* hcanx ,uint32_t nodeID){
	odrv->node_id = nodeID;
	odrv->odrv_hcanx = hcanx;
}


void odrv_calib(ODRV_t* odrv){
	cmd = ((odrv->node_id <<5) | Set_Axis_State);
	uint8_t Msg[8] = {3,0,0,0,0,0,0,0};		//full_calib
	CAN_TxMsg(odrv->odrv_hcanx, cmd , Msg ,8);

}


void odrv_setgain(ODRV_t* odrv, float pos_gain, float vel_gain, float vel_int_gain, bool save_config){

	cmd = ((odrv->node_id <<5) | Set_Pos_Gain);

	odrv->pos_gain.p = pos_gain;

	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->pos_gain.Msg , 8);

	odrv->vel_gain.vel_p = vel_gain;
	odrv->vel_gain.vel_i = vel_int_gain;
	cmd = ((odrv->node_id <<5) | Set_Vel_Gains);

	CAN_TxMsg(odrv->odrv_hcanx, cmd ,odrv->vel_gain.Msg , 8);

	if(save_config){
		cmd = ((odrv->node_id <<5) | Reboot);
		uint8_t msg[8] = {1,0,0,0,0,0,0,0};
		CAN_TxMsg(odrv->odrv_hcanx, cmd , msg , 8);
	}
}

void odrv_set_mode(ODRV_t* odrv, odrv_control_modes_t control_mode, odrv_input_modes_t input_mode){
	cmd = ((odrv->node_id <<5) | Set_Controller_Mode);

	odrv->mode.m[0] = control_mode;
	odrv->mode.m[1]	= input_mode;

	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->mode.Msg , 8);
}


void odrv_idle(ODRV_t* odrv){
	cmd = ((odrv->node_id <<5) | Set_Axis_State);
	uint8_t msg[8] = {1,0,0,0,0,0,0,0};
	CAN_TxMsg(odrv->odrv_hcanx, cmd , msg , 8);

}
void odrv_closed_loop(ODRV_t* odrv){
	cmd = ((odrv->node_id <<5) | Set_Axis_State);
	uint8_t msg[8] = {8,0,0,0,0,0,0,0};
	CAN_TxMsg(odrv->odrv_hcanx, cmd , msg , 8);

}


void odrv_input_pos(ODRV_t* odrv, float in_pos, uint16_t velff , uint16_t torqueff){

	cmd = ((odrv->node_id <<5) | Set_Input_Pos);

	odrv->input_pos.f[0] = in_pos;
	odrv->input_pos.ff[2] = velff;
	odrv->input_pos.ff[3] = torqueff;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->input_pos.Msg , 8);
}

void odrv_set_abspos(ODRV_t* odrv, float abs_pos){
	cmd = ((odrv->node_id <<5) | Set_Absolute_Position);

	odrv->abs_pos.f[0] = abs_pos;
	odrv->abs_pos.f[1] = 0.0;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->abs_pos.Msg , 8);
}

void odrv_input_vel(ODRV_t* odrv, float in_vel, float torqueff){

	cmd = ((odrv->node_id <<5) | Set_Input_Vel);

	odrv->input_vel.v[0] = in_vel;
	odrv->input_vel.v[1] = torqueff;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->input_vel.Msg , 8);
}

void odrv_input_torque(ODRV_t* odrv, float in_torque){

	cmd = ((odrv->node_id <<5) | Set_Input_Torque);

	odrv->input_torque.t[0] = in_torque;
	odrv->input_torque.t[1] = 0.0;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->input_torque.Msg , 8);
}

void odrv_set_limit(ODRV_t* odrv, float vel_lim ,float soft_cuurent_lim){

	cmd = ((odrv->node_id <<5) | Set_Limits);

	odrv->limit.f[0] = vel_lim;
	odrv->limit.f[1] = soft_cuurent_lim;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , odrv->limit.Msg , 8);

}


void ordv_clr_error(ODRV_t* odrv){

	uint8_t Msg[8] = {1,0,0,0,0,0,0,0};
	cmd = ((odrv->node_id <<5) | Clear_Errors);

	CAN_TxMsg(odrv->odrv_hcanx, cmd , Msg , 8);
	Msg[0] = 0;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , Msg , 8);
}


void odrv_stop(ODRV_t* odrv){

	cmd = ((odrv->node_id <<5) | Estop);
	uint8_t Msg[8] = {0,0,0,0,0,0,0,0};

	CAN_TxMsg(odrv->odrv_hcanx, cmd , Msg , 8);

}

// ODrive to stm

void odrv_get_encoder(ODRV_t* odrv){
	cmd = ((odrv->node_id <<5) | Get_Encoder_Estimates);
	uint8_t Msg[8] = {0};
	odrvrtr = 1;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , Msg , 8);
	memcpy(odrv->estimate , odrv_rx, 8);
	odrvrtr = 0;
}


void odrv_get_error(ODRV_t* odrv){
	cmd = ((odrv->node_id <<5) | Get_Error);
	uint8_t Msg[8] = {0};
	odrvrtr = 1;
	CAN_TxMsg(odrv->odrv_hcanx, cmd , Msg , 8);
	memcpy(odrv->error, odrv_rx, 8);
	odrvrtr = 0;
}


