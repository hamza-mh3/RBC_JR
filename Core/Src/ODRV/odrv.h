/************************************************
 * Title   : ODRV
 * Author  : Hamza Mahmoud
 * Version : 1.0
 * Date    : 23/04/2026
 * **********************************************
 * Descriptions: control BLDC motor using odrive
 *
 ************************************************/
#include "../BIOS/bios.h"
#include "../common.h"
#include <stdint.h>



typedef struct{
	CAN_HandleTypeDef* odrv_hcanx;

	struct{
		union{
			struct{
				float data0;
				float data1;
			};
			struct{
				char byte1;
				char byte2;
				char byte3;
				char byte4;
				char byte5;
				char byte6;
				char byte7;
				char byte8;
			};
		};
	}request;

	float estimate[2];   //[encoder,vel] estimates
	uint32_t error[2];		 //[active,disarm] error

	union{
		float p;
		uint8_t Msg[8];
	}pos_gain;

	union{
		struct{
			float vel_p;
			float vel_i;
		};
		uint8_t Msg[8];
	}vel_gain;

	union{
		uint32_t m[2];
		uint8_t Msg[8];
	}mode;

	union {
		float f[2];	//f[0] = pos in
		uint16_t ff[4];	// [2] velff [3] trqff
		uint8_t Msg[8];
	}input_pos;

	union {
		float v[2];
		uint8_t Msg[8];
	}input_vel;

	union {
		float t[2];
		uint8_t Msg[8];
	}input_torque;

	union {
		float f[2];
		uint8_t Msg[8];
	}limit;

	union {
			float f[2];
			uint8_t Msg[8];
		}abs_pos;

	uint32_t node_id;
	uint8_t status;

}ODRV_t;

//CMD_ID
typedef enum {
	Get_Version              = 0x000,
	Heartbeat                = 0x001,
	Estop                    = 0x002,
	Get_Error                = 0x003,
	RxSdo                    = 0x004,
	TxSdo                    = 0x005,
	Address                  = 0x006,
	Set_Axis_State           = 0x007,
	Get_Encoder_Estimates    = 0x009,
	Set_Controller_Mode      = 0x00B,
	Set_Input_Pos            = 0x00C,
	Set_Input_Vel            = 0x00D,
	Set_Input_Torque         = 0x00E,
	Set_Limits               = 0x00F,
	Set_Traj_Vel_Limit       = 0x011,
	Set_Traj_Accel_Limits    = 0x012,
	Set_Traj_Inertia         = 0x013,
	Get_Iq                   = 0x014,
	Get_Temperature          = 0x015,
	Reboot                   = 0x016,
	Get_Bus_Voltage_Current  = 0x017,
	Clear_Errors             = 0x018,
	Set_Absolute_Position    = 0x019,
	Set_Pos_Gain             = 0x01A,
	Set_Vel_Gains            = 0x01B,
	Get_Torques              = 0x01C,
	Get_Powers               = 0x01D,
	Enter_DFU_Mode           = 0x01F
}odrv_CMD_ID_t;

//ERROS
typedef enum{
	INITIALIZING = 1,
	SYSTEM_LEVEL,
	TIMING_ERROR= 4,
	MISSING_ESTIMATE= 8,
	BAD_CONFIG= 16,
	DRV_FAULT= 32,
	MISSING_INPUT= 64,
	DC_BUS_OVER_VOLTAGE= 256,
	DC_BUS_UNDER_VOLTAGE= 512,
	DC_BUS_OVER_CURRENT= 1024,
	DC_BUS_OVER_REGEN_CURRENT= 2048,
	CURRENT_LIMIT_VIOLATION= 4096,
	MOTOR_OVER_TEMP= 8192,
	INVERTER_OVER_TEMP= 16384,
	VELOCITY_LIMIT_VIOLATION= 32768,
	POSITION_LIMIT_VIOLATION= 65536,
	WATCHDOG_TIMER_EXPIRED= 16777216,
	ESTOP_REQUESTED= 33554432,
	SPINOUT_DETECTED= 67108864,
	BRAKE_RESISTOR_DISARMED= 134217728,
	THERMISTOR_DISCONNECTED= 268435456,
	CALIBRATION_ERROR= 1073741824

}odrv_errors_t;

//Control modes
typedef enum{
	VOLTAGE_CONTROL,
	TORQUE_CONTROL,
	VELOCITY_CONTROL,
	POSITION_CONTROL
}odrv_control_modes_t;

//Input modes
typedef enum{
	INACTIVE,
	PASSTHROUGH,
	VEL_RAMP,
	POS_FILTER,
	MIX_CHANNELS,
	TRAP_TRAJ,
	TORQUE_RAMP,
	MIRROR,
	TUNING
}odrv_input_modes_t;

void odrv_init(ODRV_t* odrv,CAN_HandleTypeDef* hcanx ,uint32_t nodeID);
void odrv_setgain(ODRV_t* odrv, float pos_gain, float vel_gain, float vel_int_gain, bool save_config);
void odrv_set_mode(ODRV_t* odrv, odrv_control_modes_t control_mode, odrv_input_modes_t input_mode);
void odrv_idle(ODRV_t* odrv);
void odrv_closed_loop(ODRV_t* odrv);
void odrv_input_pos(ODRV_t* odrv, float in_pos, uint16_t velff , uint16_t torqueff);
void odrv_set_abspos(ODRV_t* odrv, float abs_pos);
void odrv_input_vel(ODRV_t* odrv, float in_vel, float torqueff);
void odrv_input_torque(ODRV_t* odrv, float in_torque);
void odrv_set_limit(ODRV_t* odrv, float vel_lim ,float soft_cuurent_lim);
void ordv_clr_error(ODRV_t* odrv);
void odrv_stop(ODRV_t* odrv);
void odrv_get_encoder(ODRV_t* odrv);
void odrv_get_error(ODRV_t* odrv);







