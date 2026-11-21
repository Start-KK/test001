#include <sys/ioctl.h>
#include <stdio.h>
#include <pthread.h>
#include <unistd.h>
#include "jSerial.h"
#include "ite/ug.h"
#include "ite/itp.h"
#include "ite/itu.h"
uint8_t  BluetoothLayerFocus = 0;  //P22专有，蓝牙界面按键焦点
uint8_t  MusicLayerFocus = 0;  //P22专有，音乐界面按键焦点
uint8_t  TelePhoneLayerFocus = 0;  //P22专有，电话界面按键焦点
uint8_t  SubsupensionState =0;  //P22专有，减震状态
uint8_t  ModekeyState = 0;  //P22专有，道路模式按键
uint8_t  SelftestMode = 1;   //P22专有，自检模式，1为自检中，0为退出
uint8_t  SelftestSendToMcu = 0;   //P22专有，需要同步发送信息给MCU
uint32_t self_test_tick = 0;  //自检计数器
uint8_t  McuUpgradeProcessShow =0;   //P22专有，MCU的升级进度
int key_send = 0;  //发送给mcu按键值
uint8_t jl_phone_state = 0;
uint8_t  SelftestSendToMcu_state = 0;  
int SendToMcu_speed = 0;
int send_to_mcu_cur_dvr = 0;//dvr列表无法切按键
int send_to_mcu_dvr_state = 0;//左右盲区无法切按键
int send_to_mcu_app_connect_state = 0;//app连接重置时按键重置
int app_connect_state = 0;
uint32_t SendMCU_Light_Flag = 0;//发送给mcu 灯的状态
uint8_t EnableFlashDvrPhoto = 0;//抓拍录制状态显示
int coutRightIcon = -1;
int coutLeftIcon = -1;
int coutBeamIcon = -1;
int coutEfiIcon = -1;
int coutabsIcon = -1;
int coutoilIcon = -1;

int jl_time_year_high = 0;
int jl_time_year_low = 0;
int jl_time_month = 0;
int jl_time_day = 0;
int jl_time_hour = 0;
int jl_time_minute = 0;
int jl_time_sec = 0;
int jl_sys_time_flag = 0;
int jl_factory = 0;
int JL_factory_open_dvr = 0;
int tire_clean_state = 0;
int jl_get_weather_state = 0;

int send_mcu_update_state = 0;
int send_tick_state = 0;
uint8_t JL_screen_state = 0;
uint8_t NTC_Temp_state = 0;
uint8_t JL_error_state = 0;
uint8_t JL_reply_talkback_state = 0;
uint8_t JL_take_state = 1; //抓拍成功
uint8_t usb_state = 0;//usb状态
int Send_Mcu_Tire_F_count=0;
int Send_Mcu_Tire_R_count=0;
int Send_Mcu_Tire_F_lost_count = 0;
int Send_Mcu_Tire_R_lost_count = 0;
int send_F_Tire_warn_state = 0;
int send_R_Tire_warn_state = 0;
tyre_status_t tyre_setStarus[2];
tyre_save_value_t tyre_bt_Value[2] = { {{0, 0, 0, 0, 0, 0}, 0, 0, 0, {0, 0}},
                                   {{0, 0, 0, 0, 0, 0}, 0, 0, 0, {0, 0}} };
int bt_start_learn[2] = {0};
int bt_clean_learn;


int send_mcu_bt_id0 = 0;
int send_mcu_bt_id1 = 0;
int send_mcu_bt_id2 = 0;
int send_mcu_bt_id3 = 0;
int send_mcu_bt_id4 = 0;
int send_mcu_bt_id5 = 0;
int send_mcu_bt_tirepressure0 = 0;
int send_mcu_bt_tirepressure1 = 0;
int send_mcu_bt_tiretemp = 0;
int send_mcu_bt_tirestatus = 0;
#if !defined(_WIN32)    // windos 上不能用ITE的串口哦
int   UPDATE_MSG_BUFFER_SIZE = 4096;//定义一个消息的最大长度,目前使用82
int  mculength = 4096;  //默认mcu数据长度128
uint8_t serialport_buffer[4096 + 20] = {0};
mcu_Update_ST_t mcu_UpdateSt;//发送mcu升级文件数据
UPDATE_RECEIVE_BUF Update_pro_receive_buf;
uint8_t mcu_data_update[256 * 1024] = { 0 };  //MCU升级数据, 最多4k 一包
uint8_t length_state = 0;
sem_t UartSem;
void UartCallback(void* arg1, uint32_t arg2)
{
	//don`t add any codes here.
	sem_post(&UartSem);
}

bool checkMcuUpgrade(){
	return isMcuUpgrade;
}
void setMcuUpgradeState(bool bo) {
	isMcuUpgrade = bo;
	if (bo)
		printf(">>>>> McuUpgradeState  \n");
}
void SerialPort_MSG_decode(uint8_t *RecData, int mculen)
{
	/*for(int i =0;i<mculength;i++ ){
		printf("%x;", RecData[i]);
	}
	printf("\r\n");*/
	//printf(">>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>SerialPort_MSG_decode len = %d\n",mculen);

	/*把串口数据 传给库处理*/
	jceLoadMcuData(RecData, mculen);

	/*以下的几种方式 测试，取值 是OK的 */

	/** 串口测试OK **/
}
void SendTick() {
	static int old_tick = 0;
	static bool fisrt_state = true;
	static int send_tire_state = 1;
	if (fisrt_state) {
		fisrt_state = false;
		old_tick = SDL_GetTicks();
	}
	int new_tick = SDL_GetTicks();
	if ((new_tick - old_tick) > 5 * 1000 && send_tire_state==1)
	{
		send_tire_state = 0;
	}
    static int jl_flag = 0;
    uint8_t tick[48];
	tick[0] = 0x55;
	tick[1] = 0xae;  //0x00,0x00,0x00,0x02,0x00
	tick[2] = 0x00;
	tick[3] = 0x00;
	tick[4] = 0x00;
	tick[5] = (sizeof(tick) / sizeof(tick[0])) - 8;  // appendlen
	tick[6] = 0x00;  //headchecksum
	for (int i = 0;i < 4;i++)
	{
		tick[6] = tick[6] + tick[i + 2];
	}
	tick[7] = 0;  //appendchecksum
	tick[8] = JL_screen_state;		//投屏状态
	tick[9] = SendMCU_Light_Flag;   //各种灯的显示状态.bit0:左转;bit1:右转;bit2:ABS;bit3:远光;bit4:发动机故障;
	tick[12] = jl_phone_state;		//蓝牙电话状态
	tick[13] = jl_sys_time_flag; //mcu收到1再记录时间
    if (jl_sys_time_flag > 0)
    {
         jl_flag = jl_flag + 1;
        if (jl_flag > 3)
        {
            jl_flag = 0;
            jl_sys_time_flag = 0;
        }
    }
    tick[14] = jl_time_year_high; //年高位
    tick[15] = jl_time_year_low; //年低位
    tick[16] = jl_time_month; //月
    tick[17] = jl_time_day; //日
    tick[18] = jl_time_hour; //时
    tick[19] = jl_time_minute; //分
    tick[20] = jl_time_sec; //秒
	if (jl_factory == 0x39 || tire_clean_state==1 || send_tire_state==1) {
		for (int i = 21; i <= 40; i++) {
			tick[i] = 0;
		}
		if (tire_clean_state == 1) {
			if (SelftestSendToMcu_state == 1) {
				tick[10] = SendToMcu_speed >> 8 & 0xff;
				tick[11] = SendToMcu_speed & 0xff;
			}
			else {
				tick[10] = 0;
				tick[11] = 0;
			}
		}
		else {
			tick[10] = 0;
			tick[11] = 0;
		}
	}
	else {
		if (SelftestSendToMcu_state == 1) {
			tick[10] = SendToMcu_speed >> 8 & 0xff; //车速高位
			tick[11] = SendToMcu_speed & 0xff;		//车速低位
		}
		else {
			tick[10] = 0;
			tick[11] = 0;
		}
		tick[21] = tyre_bt_Value[0].tyre_address[0];//胎压id 压力
		tick[22] = tyre_bt_Value[0].tyre_address[1];
		tick[23] = tyre_bt_Value[0].tyre_address[2];
		tick[24] = tyre_bt_Value[0].tyre_address[3];
		tick[25] = tyre_bt_Value[0].tyre_address[4];
		tick[26] = tyre_bt_Value[0].tyre_address[5];
		tick[27] = tyre_bt_Value[0].tyre_pressure[0];
		tick[28] = tyre_bt_Value[0].tyre_pressure[1];
		tick[29] = tyre_bt_Value[0].tyre_temperature;
		tick[30] = tyre_bt_Value[0].tyre_status;

		tick[31] = tyre_bt_Value[1].tyre_address[0];
		tick[32] = tyre_bt_Value[1].tyre_address[1];
		tick[33] = tyre_bt_Value[1].tyre_address[2];
		tick[34] = tyre_bt_Value[1].tyre_address[3];
		tick[35] = tyre_bt_Value[1].tyre_address[4];
		tick[36] = tyre_bt_Value[1].tyre_address[5];
		tick[37] = tyre_bt_Value[1].tyre_pressure[0];
		tick[38] = tyre_bt_Value[1].tyre_pressure[1];
		tick[39] = tyre_bt_Value[1].tyre_temperature;
		tick[40] = tyre_bt_Value[1].tyre_status;
	}

	tick[41] = send_to_mcu_cur_dvr; //DVR焦点 1：设置界面不进入DVR功能
	tick[42] = app_connect_state;		//APP连接状态 1：设置界面不进入DVR相关功能
	tick[43] = NTC_Temp_state;		//NTC温度状态
	tick[44] = send_to_mcu_dvr_state; //左右转不能切按键
	tick[45] = send_to_mcu_app_connect_state;//app连接后，无法进入dvr设置，需要重置按键，才能切换设置菜单
	
	if (tick[45]) {
		printf("==============tick[45]============%d\n", tick[45]);
	}
	tick[46] = 0;			//发给MCU灯的信息

	if (coutLeftIcon > 0) {
		tick[46] |= 0x01;  //左转
	}
	if (coutRightIcon > 0) {
		tick[46] |= 0x02;  //右转
	}

	if (coutabsIcon > 0) {
		tick[46] |= 0x04;  //ABS
	}
	if (coutBeamIcon > 0) {
		tick[46] |= 0x08;  //远光灯
	}

	if (coutEfiIcon > 0) {
		tick[46] |= 0x10;  //发动机故障
	}

	tick[47] = usb_state;
	for (int i = 0; i < tick[5]; i++)
	{
		tick[7] = tick[7] + tick[i + 8]; 
	}
	static int old_41 = 0;
	int new_41 = tick[41];
	if (old_41 != new_41) {
		printf("tick[41]============%d\n", tick[41]);
		old_41 = new_41;
	}

	write(MCU_PORT, tick, sizeof(tick) / sizeof(tick[0]));
}
void Send_wifiupdate_mcu()
{
	send_tick_state = 1;
	uint8_t in[] = { 0x55,0xAE,0x00,0x0A,0x07,0x00,0x11,0x00 };//wifi 下载完 MCU文件后，进入升级所要发送的报文
	int siz = sizeof(in) / sizeof(in[0]);
	write(MCU_PORT, in, siz);
	printf("##########################################################    Send: CMD_REBOOT\n");
	printf("##########################################################    Send: CMD_REBOOT\n");
	printf("##########################################################    Send: CMD_REBOOT\n");
	printf("##########################################################    Send: CMD_REBOOT\n");
}

void SerialPort_sendTranRead(int data, int len, uint8_t* filedata, uint8_t ch1, uint8_t ch2, uint8_t ch3, uint8_t ch4)
{
	// TODO SerialPort_sendTranRead
	//15+len
	memset(serialport_buffer, 0, sizeof(serialport_buffer));
	serialport_buffer[0] = 0x55;
	serialport_buffer[1] = 0xAE;
	serialport_buffer[2] = 0;
	serialport_buffer[3] = 10;
	serialport_buffer[4] = data;
	serialport_buffer[5] = (len + 7);//文件数据长度，加上地址等7个字节
	serialport_buffer[6] = 0;//有效字节累加
	//serialport_buffer[6] = serial + cmd + data + appendLen
	for (int i = 0;i < 4;i++)
	{
		serialport_buffer[6] = serialport_buffer[6] + serialport_buffer[i + 2];
	}

	serialport_buffer[8] = 2;  //状态 2 ok, 1 error
	serialport_buffer[9] = len;    //长度
	serialport_buffer[10] = (len >> 8);  //长度高字节
	serialport_buffer[11] = ch1;  // 起始地址  低字节
	serialport_buffer[12] = ch2;  //
	serialport_buffer[13] = ch3;   //
	serialport_buffer[14] = ch4;   //起始地址  高字节

	for (int i = 0; i < len; i++) {
		serialport_buffer[15 + i] = filedata[i];
	}
	serialport_buffer[7] = 0;
	for (int i = 0; i < len + 7; i++)//获得appendchecksum
	{
		serialport_buffer[7] = serialport_buffer[7] + serialport_buffer[i + 8]; //从第9个开始拼
	}
	/*通过串口发送给MCU, 这里要注意是异步发送，等待线程中发送完成需要时间*/
	write(MCU_PORT, serialport_buffer, len + 15);
}
void SerialPort_sendTransOpen(int data, int filelen)
{
	//serialport_buffer.resize(8+5);  //协议定义了open情况下append_len = 5,加上协议头共13个byte
	memset(serialport_buffer, 0, sizeof(serialport_buffer));
	serialport_buffer[0] = 0x55;
	serialport_buffer[1] = 0xAE;
	serialport_buffer[2] = 0;
	serialport_buffer[3] = 10;      //
	serialport_buffer[4] = data;     //
	serialport_buffer[5] = 5;//数据长度
	serialport_buffer[6] = 0;//有效字节累加
	for (int i = 0;i < 4;i++)
	{
		serialport_buffer[6] = serialport_buffer[6] + serialport_buffer[i + 2];
	}
	serialport_buffer[8] = 4;   //打开成功
	serialport_buffer[9] = (filelen);
	serialport_buffer[10] = (filelen >> 8);
	serialport_buffer[11] = (filelen >> 16);
	serialport_buffer[12] = (filelen >> 24);
	serialport_buffer[7] = 0;//appendchecksum
	for (int i = 0;i < 5;i++)
	{
		serialport_buffer[7] = serialport_buffer[7] + serialport_buffer[i + 8];
	}
	/*通过串口发送给MCU, 这里要注意是异步发送，等待线程中发送完成需要时间*/
	write(MCU_PORT, serialport_buffer, 8 + 5);
}
static FILE *fdMcu;   //mcu文件描述符
uint32_t checkMcuBinState(FILE *fp) {
	if (fp == NULL) {
		printf("[jcelib] Mcu.bin not exists \n");
		return 0;
	}
	else {
		if (fseek(fp, 0, SEEK_END) == 0 && ftell(fp) == 0) {
			printf("[jcelib] Mcu.bin  size 0\n");
			return 0;
		}
		else {
			printf("[jcelib]  Mcu.bin  exists !\n");
			return ftell(fp);
		}
	}
	return 0;
}
void analyMcuUpdate(unsigned char *RecData, int bytes)
{
	//send_tick_state = 1;
	send_mcu_update_state = 1;
	uint8_t upgrade_work = RecData[4];
	uint8_t upgrade_data_len = RecData[5];  //长度
	static uint32_t SendDataLen = 0;
	if (bytes < 8 + upgrade_data_len)
	{
		printf(" <<##mcu##>> Error analyMcuUpdate  bytes < 8 + upgrade_data_len \n");
		return;
	}
#ifndef _WIN32
	DisNorSWProtect();
#endif
	//*******************************************************************
	//进入到这里，UI 要直接弹窗显示MCU 的升级进度了。
	//以哈雷为例子，要切换到设置界面 --> 版本号界面，显示弹窗
	//*******************************************************************
	if (upgrade_work == TRANS_OPEN)
	{
		fdMcu = fopen(MCULOCAL_FILE, "r");
		mcu_UpdateSt.state = 2; //进入与MCU的升级通信了，正常UI应该解除工作逻辑不应卡死，不应投屏
	   //******************************************** 9.MCU升级 ********************************
		if (1)    // ----------------------------- wifi 已经下载文件在本地
		{
			printf("*****************\n");
			printf("burn mcu start\n");
			printf("*****************\n");
			McuUpgradeProcessShow = 1;  //通知UI，要弹窗显示进度条
			mcu_UpdateSt.len = 0;
			mcu_UpdateSt.address = 0;
			mcu_UpdateSt.progress = 0;
			mcu_UpdateSt.len = checkMcuBinState(fdMcu);
			if (mcu_UpdateSt.len < 50*1024)    //文件不存在或读取不到的情况
			{
				printf("mcu update file:  open error \n");
				mcu_UpdateSt.len = 0;
				fclose(fdMcu);
				fdMcu = fopen(MCULOCAL_BAK_FILE, "r");  //直接从备份中升级
				mcu_UpdateSt.len = checkMcuBinState(fdMcu);
				//return;
			}
			printf("mcu update file:  len =%d  \n", mcu_UpdateSt.len);
			printf("mcu update file:  address =%d  \n", mcu_UpdateSt.address);
			SerialPort_sendTransOpen(TRANS_OPEN, mcu_UpdateSt.len);//回复请求文件的长度
			SendDataLen = 0;
			memset(mcu_data_update, 0xAA, sizeof(mcu_data_update));
			fseek(fdMcu, 0, SEEK_SET);
			fread(mcu_data_update,1, mcu_UpdateSt.len, fdMcu);  //将MCU.bin文件内容整个读到buf中
			fclose(fdMcu);
			printf("$$$$ %x, %x, %x \n", mcu_data_update[0], mcu_data_update[1], mcu_data_update[2]);
		}
	}
	else if (upgrade_work == TRANS_READ)
	{
		if (bytes < 14)
		{
			return;
		}
		if (mcu_UpdateSt.len > 0)
		{
			int Readlen = FILL16(RecData[9], RecData[8]);
			printf("TRANS_READ Readlen  =%d \n", Readlen);
			uint32_t andress = FILL32(RecData[13], RecData[12], RecData[11], RecData[10]);
			printf("mcu offset13= %d \n", RecData[13]);
			printf("mcu offset12= %d \n", RecData[12]);
			printf("mcu offset11= %d \n", RecData[11]);
			printf("mcu offset10= %d \n", RecData[10]);
			printf("mcu andress = %d \n", andress);
			if (mcu_UpdateSt.len < andress + Readlen)
			{
				printf("ERROR  SerialPort::  analyMcuUpdate    mcu_UpdateSt.len < andress + Readlen");
			}
			else
			{
				//读取到MCU 升级 bin文件 并回复给MCU 
				printf("#############andress =%d; %x ; %x ; %x; \n", andress,
					mcu_data_update[andress], mcu_data_update[andress+1], mcu_data_update[andress + 2]);
				printf("mcu_data_update len= %d \n", Readlen);
			}
			SerialPort_sendTranRead(TRANS_READ, Readlen, &mcu_data_update[andress], RecData[10], RecData[11], 
				RecData[12], RecData[13]);
			SendDataLen = andress + Readlen;
			mcu_UpdateSt.progress = SendDataLen * 100 / mcu_UpdateSt.len;
            printf("********mcu ota progress =%d \n", mcu_UpdateSt.progress);
			if (mcu_UpdateSt.progress>=97) { //升级接近完成时，删除备份的MCU文件
				int removeret = remove(MCULOCAL_FILE);
				printf("remove MCU_bak.bin result =%d \n", removeret);
				ioctl(ITP_DEVICE_NOR, ITP_IOCTL_FLUSH, NULL);
			}
			if (mcu_UpdateSt.progress >= 99)
			{
				send_tick_state = 0;
			}
			if (SendDataLen * 100 / mcu_UpdateSt.len > 70)
			{
				//进度 >70 ,即将升级完成
			}
				if (mcu_UpdateSt.progress >= 97)
				{
					McuUpgradeProcessShow = 0;
					mcu_UpdateSt.progress = 0;
				}
			printf("SerialPort::analyMcuUpdate    SendDataLen: %d \n", SendDataLen);
		}
	}
	else if (upgrade_work == TRANS_CLOSE)
	{
		printf("SerialPort::analyMcuUpdate  STATE  : TRANS_CLOSE\n");
	}
	else if (upgrade_work >= 8)
	{  //目前mcu 发的是这个，表示要升级系统板子

	}
}
void Send_wifiupdate_rootfs()
{
	char in[] = { 0x55,0xAE,0x00,0x0A,0x08,0x00,0x12,0x00 };//wifi 下载完 rootfs.ext4 文件后，进入升级所要发送的报文
	int siz = sizeof(in) / sizeof(in[0]);
	write(MCU_PORT, in, siz);
	printf("[ldd]  ****************** Send_wifiupdate_rootfs **************************\n");
}
void Send_wifiupdate_tire()
{
	char in[] = { 0x55,0xAE,0x00,0x0A,0x09,0x00,0x13,0x00 };//胎压下载完 tire 文件后，进入升级所要发送的报文
	int siz = sizeof(in) / sizeof(in[0]);
	write(MCU_PORT, in, siz);
	write(MCU_PORT, in, siz);
	printf("[ldd]  ************************* Send_wifiupdate_tire *****************************\n");
}
void* initialUartToMcu(void* arg)
{
	uint8_t rev[UPDATE_MSG_BUFFER_SIZE];
	uint8_t sev[UPDATE_MSG_BUFFER_SIZE];
	uint8_t sendtr1[16] = { 0xFF, 0x10, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x4E };
	int len = 0, position = 0;

	printf(">>>>>>>>>>>>>>>>> Start uart test!\n");
	//sem_init(&UartSem, 0, 0);
	/*串口在系统端已经有初始化，因此使用串口时不用重新初始化*/
	//itpRegisterDevice(MCU_PORT, &itpDeviceUart2);
	//ioctl(MCU_PORT, ITP_IOCTL_INIT, NULL);
#ifdef CFG_UART0_ENABLE
	//ioctl(MCU_PORT, ITP_IOCTL_RESET, NULL);
#endif
	//ioctl(MCU_PORT, ITP_IOCTL_REG_UART_CB, (void*)UartCallback);

	while (1)
	{
		//sem_wait(&UartSem);
		memset(rev, 0, UPDATE_MSG_BUFFER_SIZE);
		memset(sev, 0, UPDATE_MSG_BUFFER_SIZE);
		usleep(30 * 1000);  //10 ms , 根据不同协议确定休眠间隔
		
		len = read(MCU_PORT, rev, UPDATE_MSG_BUFFER_SIZE);
		//printf("############len =%d \n", len);
		if (len > 0)
		{
			position = 0;
			while (len--) {
				//printf("rev[%d]=====%02x\n", position, rev[position]);
				SerialPort_RecvHandle(rev[position]);
				position++;
			}
		}
	}
}

uint8_t Checksum_Calculate(uint8_t *data, uint8_t length)
{
	uint8_t i;
	uint8_t checksum = 0;
	for (i = 0;i < length;i++)
	{
		checksum += data[i];
	}
	return(checksum);
}
void SerialPort_RecvHandle(uint8_t data)
{
	static uint8_t head[2] = { 0x00,0x00 };
	static uint8_t position = 0;
	uint8_t ch;							//	用来保留从缓冲区里读出来的当前字符
	int  length = UPDATE_MSG_BUFFER_SIZE;//,cmd; 默认128
	int checkUpgrade = 0;  // 如果连续几次都是短数据，则应该是进入了升级。  之所以多这个判断，主要曾经遇到过瞎猫，开机刚好乱码进了升级状态
	uint8_t  dlc = 0;
	bool checkSumError;
	uint8_t * p = Update_pro_receive_buf.tempMSGbuffer;
	if (Update_pro_receive_buf.filling == 0)
	{
		//第一个字节
		if (position == 0)
		{
			head[0] = data;
			position = 1;
		}
		else  //第二个字节
		{
			head[1] = data;

			if ((head[0] == PROTOCOLUART_HEADER_1) && (head[1] == PROTOCOLUART_HEADER_2))   //如果 开头符合0x55AE
			{
				Update_pro_receive_buf.filling = 1;          //表示开始抓包
				Update_pro_receive_buf.tempMSGbuffer[0] = head[0];
				Update_pro_receive_buf.tempMSGbuffer[1] = head[1];
				Update_pro_receive_buf.datalenth = 2;           //抓包到的位置，表示从此位置插入buf
				length_state = 0;
				length = UPDATE_MSG_BUFFER_SIZE;
				Update_pro_receive_buf.datalenth_actual = UPDATE_MSG_BUFFER_SIZE - 1;
				//cmd=0;
			}
			else
			{
				head[0] = head[1];
				position = 1; //别漏了这里 ,注意，这里要是position=1;  而不是position=0;
			}
		}
	}

	else if (Update_pro_receive_buf.filling == 1)                                       //开始抓包内容
	{
		Update_pro_receive_buf.tempMSGbuffer[Update_pro_receive_buf.datalenth] = data;

		if ((Update_pro_receive_buf.datalenth >= 7))
		{
			if (!length_state)
			{
				if (Update_pro_receive_buf.tempMSGbuffer[5] >= (UPDATE_MSG_BUFFER_SIZE - 8))
				{
					Update_pro_receive_buf.datalenth_actual = (UPDATE_MSG_BUFFER_SIZE - 1);
				}
				else
				{
					Update_pro_receive_buf.datalenth_actual = Update_pro_receive_buf.tempMSGbuffer[5] + 8;
				}
				length_state = 1;
			}
		}
		Update_pro_receive_buf.datalenth++;
		if (Update_pro_receive_buf.datalenth >= Update_pro_receive_buf.datalenth_actual)
		{
			if (Update_pro_receive_buf.datalenth == COMM_HEAD_LEN)	//8个字节
			{
				ch = p[2] + p[3] + p[4] + p[5];

				if (ch != p[6]) { //aproR.com->headChecksum = p[6]
					printf("\n##Checksum_error \n");
					Update_pro_receive_buf.filling = 0;
					Update_pro_receive_buf.datalenth = 0;
					Update_pro_receive_buf.datalenth_actual = 0;
					return;
				}
			}
       
			/*printf("\nUpdate_pro_receive_buf.datalenth =%d  \n", Update_pro_receive_buf.datalenth);
			//抓打印留
         
			printf("\n");
			for(int i =0;i< Update_pro_receive_buf.datalenth;i++)
			{
				printf("%02x ", Update_pro_receive_buf.tempMSGbuffer[i]);
			}
			printf("\n");
            */
			if (Update_pro_receive_buf.tempMSGbuffer[3] == 0x0A && Update_pro_receive_buf.datalenth < 50) {  //表示是升级模式 , y
				analyMcuUpdate(Update_pro_receive_buf.tempMSGbuffer, Update_pro_receive_buf.datalenth);  // 分析 MCU 发来的升级指令
				setMcuUpgradeState(true);  // 收到2包MCU 升级数据结构，认为进入了升级状态，则不检测checksum
			}
			else {
				setMcuUpgradeState(false);  // 收到2包MCU 升级数据结构，认为进入了升级状态，则不检测checksum
				if (Update_pro_receive_buf.datalenth == p[5] + COMM_HEAD_LEN) { //p[7] = aproR.comm->appendLen
					int i, j;
					j = p[5];
					ch = 0;
                    //printf("j= %d\n", j);
					if (j)
					{
						p[COMM_HEAD_LEN + 4] = j - 6;
						ch = Checksum_Calculate(&p[COMM_HEAD_LEN + 2], j - 3);
					}
                    //printf("\n111APP_Checksum************ %d, %d\n", p[j + 7], ch);
					if (ch == p[j + 7])
					{
						//第二道校验，防错概率更好
                     
						ch = Checksum_Calculate(&p[8], j);
						if (ch == p[7]) {
							SendTick();  //发送心跳给MCU
							SerialPort_MSG_decode(Update_pro_receive_buf.tempMSGbuffer, Update_pro_receive_buf.datalenth);
							//static int mcu_data_count = 0; //延迟了5才发，暂时注释掉
							//mcu_data_count++;
							//if (mcu_data_count > 5)
							//	mcu_data_count = 5;
							//if (send_tick_state == 0 && mcu_data_count==5) {
							//	SendTick();  //发送心跳给MCU
							//}
                        }
                        else {
                            printf("\nAPP_Checksum_error2222************ %d, %d\n", p[7], ch);
                        }
					}
					else
					{
						printf("\nAPP_Checksum_error************ %d, %d\n", p[j + 7],ch);
					}
				}
			}
			Update_pro_receive_buf.filling = 0;
			Update_pro_receive_buf.datalenth = 0;
			Update_pro_receive_buf.datalenth_actual = 0;
		}

	}
}
#endif




