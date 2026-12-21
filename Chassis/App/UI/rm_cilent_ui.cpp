#include "rm_cilent_ui.hpp"
#include "referee.hpp"
extern "C"{
#include "stdlib.h"
#include "stdio.h"
#include "crc.h"
#include "freertos.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
}

unsigned char UI_Seq = 0; //数据包序号

extern UART_HandleTypeDef huart8;//引用一个用于控制 UART6 （通用异步收发传输器）的句柄变量
/*UART_HandleTypeDef 是一个结构体类型，用于存储 UART 的配置和状态信息。
通过创建一个 UART_HandleTypeDef 类型的变量，并将其命名为 huart2，我们可以使用这个变量来管理 UART6 的通信操作*/

static HAL_StatusTypeDef Referee_Send_Frame(uint8_t *msg, uint16_t len)
{
    return HAL_UART_Transmit(&REFEREE_USART, msg, len, 20);
}

/****************************************串口驱动映射************************************/
//包装，传输单个字节
void UI_SendByte(unsigned char ch)
{
	HAL_UART_Transmit(&REFEREE_USART,&ch,sizeof(unsigned char),1);
}

/********************************************删除操作*************************************
**参数：Del_Operate  对应头文件删除操作
        Del_Layer    要删除的层 取值0-9
*****************************************************************************************/
//用于发送删除操作的命令帧给UI客户端
void UI_Delete(uint8_t Del_Operate, uint8_t Del_Layer)
{
    unsigned char *framepoint;   //读写指针
    uint16_t frametail = 0xFFFF; //CRC16校验值
    int loop_control;            //For函数循环控制

    UI_Packhead framehead;     //命令帧的帧头信息结构体
    UI_Data_Operate datahead;  //命令帧的操作数据结构体
    UI_Data_Delete del;        //命令帧的删除操作结构体

    framepoint = (unsigned char *)&framehead;

    framehead.SOF = UI_SOF;
    framehead.Data_Length = 8;
    framehead.Seq = UI_Seq;
    framehead.CRC8 = Get_CRC8_Check_Sum(framepoint, 4, 0xFF);
    framehead.CMD_ID = UI_CMD_Robo_Exchange; //标识命令帧的类型

    datahead.Data_ID = UI_Data_ID_Del;
    datahead.Sender_ID = Robot_ID;
    datahead.Receiver_ID = Cilent_ID; //填充操作数据

    del.Delete_Operate = Del_Operate;
    del.Layer = Del_Layer; 
		//复制删除操作以及删除内容

    frametail = Get_CRC16_Check_Sum(framepoint, sizeof(framehead), frametail);
		//对帧头 framehead 进行 CRC16 校验计算
    framepoint = (unsigned char *)&datahead;
    frametail = Get_CRC16_Check_Sum(framepoint, sizeof(datahead), frametail);
		//对操作数据 datahead 进行 CRC16 校验计算
    framepoint = (unsigned char *)&del;
    frametail = Get_CRC16_Check_Sum(framepoint, sizeof(del), frametail); 
		//对删除数据 del 进行 CRC16 校验计算
    framepoint = (unsigned char *)&framehead;

    //逐字节发送数据
		for (loop_control = 0; loop_control < sizeof(framehead); loop_control++)
    {
        UI_SendByte(*framepoint);
        framepoint++;
    }

    framepoint = (unsigned char *)&datahead;

    for (loop_control = 0; loop_control < sizeof(datahead); loop_control++)
    {
        UI_SendByte(*framepoint);
        framepoint++;
    }

    framepoint = (unsigned char *)&del;

    for (loop_control = 0; loop_control < sizeof(del); loop_control++)
    {
        UI_SendByte(*framepoint);
        framepoint++;
    } //发送所有帧

    framepoint = (unsigned char *)&frametail;

    for (loop_control = 0; loop_control < sizeof(frametail); loop_control++)
    {
        UI_SendByte(*framepoint);
        framepoint++; //发送CRC16校验值
    }
		
    UI_Seq++; //包序号+1
}
/************************************************绘制直线*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Width    图形线宽
        Start_x、Start_y    开始坐标
        End_x、End_y   结束坐标
**********************************************************************************************************/
void Line_Draw(
    Graph_Data *image,
    char imagename[3],
    uint32_t Graph_Operate,
    uint32_t Graph_Layer,
    uint32_t Graph_Color,
    uint32_t Graph_Width,
    uint32_t Start_x,
    uint32_t Start_y,
    uint32_t End_x,
    uint32_t End_y)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];

    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Graph_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->end_x = End_x;
    image->end_y = End_y;
}

/************************************************绘制矩形*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Width    图形线宽
        Start_x、Start_x    开始坐标
        End_x、End_y   结束坐标（对顶角坐标）
**********************************************************************************************************/
void Rectangle_Draw(
    Graph_Data *image,
    char imagename[3],
    uint32_t Graph_Operate,
    uint32_t Graph_Layer,
    uint32_t Graph_Color,
    uint32_t Graph_Width,
    uint32_t Start_x,
    uint32_t Start_y,
    uint32_t End_x,
    uint32_t End_y)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];

    image->graphic_tpye = UI_Graph_Rectangle;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Graph_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->end_x = End_x;
    image->end_y = End_y;
}

/************************************************绘制整圆*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Width    图形线宽
        Start_x、Start_x    圆心坐标
        Graph_Radius  图形半径
**********************************************************************************************************/
void Circle_Draw(
    Graph_Data *image,
    char imagename[3],
    uint32_t Graph_Operate,
    uint32_t Graph_Layer,
    uint32_t Graph_Color,
    uint32_t Graph_Width,
    uint32_t Start_x,
    uint32_t Start_y,
    uint32_t Graph_Radius)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];

    image->graphic_tpye = UI_Graph_Circle;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Graph_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->radius = Graph_Radius;
}

/************************************************绘制圆弧*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Width    图形线宽
        Graph_StartAngle,Graph_EndAngle    开始，终止角度
        Start_y,Start_y    圆心坐标
        x_Length,y_Length   x,y方向上轴长，参考椭圆
**********************************************************************************************************/
void Arc_Draw(
    Graph_Data *image,
    char imagename[3],
    uint32_t Graph_Operate,
    uint32_t Graph_Layer,
    uint32_t Graph_Color,
    uint32_t Graph_StartAngle,
    uint32_t Graph_EndAngle,
    uint32_t Graph_Width,
    uint32_t Start_x,
    uint32_t Start_y,
    uint32_t x_Length,
    uint32_t y_Length)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];

    image->graphic_tpye = UI_Graph_Arc;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Graph_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->start_angle = Graph_StartAngle;
    image->end_angle = Graph_EndAngle;
    image->end_x = x_Length;
    image->end_y = y_Length;
}

/************************************************绘制浮点型数据*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Width    图形线宽
        Graph_Size     字号
        Graph_Digit    小数位数
        Start_x、Start_x    开始坐标
        Graph_Float   要显示的变量
**********************************************************************************************************/
void Float_Draw(
    Float_Data *image,
    char imagename[3],
    uint32_t Graph_Operate,
    uint32_t Graph_Layer,
    uint32_t Graph_Color,
    uint32_t Graph_Size,
    uint32_t Graph_Digit,
    uint32_t Graph_Width,
    uint32_t Start_x,
    uint32_t Start_y,
    float Graph_Float)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];

    image->graphic_tpye = UI_Graph_Float;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Graph_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->start_angle = Graph_Size;
    image->end_angle = Graph_Digit;
    image->graph_Float = Graph_Float;
}

/************************************************绘制字符型数据*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Width    图形线宽
        Graph_Size     字号
        Start_x、Start_y    开始坐标
        *Char_Data          待发送字符串开始地址
**********************************************************************************************************/
void Char_Draw(
    String_Data *image,
    char imagename[3],
    uint32_t Graph_Operate,
    uint32_t Graph_Layer,
    uint32_t Graph_Color,
    uint32_t Graph_Size,
    uint32_t Graph_Width,
    uint32_t Start_x,
    uint32_t Start_y,
    const char *Char_Data)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->Graph_Control.graphic_name[2 - i] = imagename[i];

    image->Graph_Control.graphic_tpye = UI_Graph_Char;
    image->Graph_Control.operate_tpye = Graph_Operate;
    image->Graph_Control.layer = Graph_Layer;
    image->Graph_Control.color = Graph_Color;
    image->Graph_Control.width = Graph_Width;
    image->Graph_Control.start_x = Start_x;
    image->Graph_Control.start_y = Start_y;
    image->Graph_Control.start_angle = Graph_Size;
    image->Graph_Control.end_angle = strlen(Char_Data);

    strcpy(image->show_Data,Char_Data);
}

//只渲染一个图形(简化代码)
void My_Graph_Refresh(Graph_Data *Graph)
{
    Referee_n::RefereeData_t *referee =& (Referee_n::referee_c::GetInstance()->referee_data_);
    if (!referee) return; // 空指针保护
    static uint8_t msg[ALL_GRAPH_LEN];
    UI_Packhead framehead;
    framehead.SOF = UI_SOF;
    framehead.Data_Length = UI_DATA_OPERATE_LEN + GRAPH_DATA_LEN;
	//数据帧的数据长度 = 操作数据部分的长度 + 图形数据部分的长度
    framehead.Seq = UI_Seq;
    framehead.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&framehead, 4, 0xff); //CRC8校验
    framehead.CMD_ID = 0x0301;

    UI_Data_Operate data_operate;
    data_operate.Data_ID = UI_Data_ID_Draw1;  //表示绘制操作
    data_operate.Sender_ID = referee->Robot_Status.robot_id ;
    if (data_operate.Sender_ID == UI_Data_RobotID_BStandard1) {//根据不同的机器人ID，可以选择不同的UI客户端作为接收方
        data_operate.Receiver_ID = UI_Data_CilentID_BStandard1;
    }else if (data_operate.Sender_ID == UI_Data_RobotID_RStandard1){
        data_operate.Receiver_ID = UI_Data_CilentID_RStandard1;
    }else if (data_operate.Sender_ID == UI_Data_RobotID_BStandard2){
        data_operate.Receiver_ID = UI_Data_CilentID_BStandard2;
	}else if (data_operate.Sender_ID == UI_Data_RobotID_RStandard2){
        data_operate.Receiver_ID = UI_Data_CilentID_RStandard2;
    }else if (data_operate.Sender_ID == UI_Data_RobotID_BStandard3){
        data_operate.Receiver_ID = UI_Data_CilentID_BStandard3;
	}else if (data_operate.Sender_ID == UI_Data_RobotID_RStandard3){
        data_operate.Receiver_ID = UI_Data_CilentID_RStandard3;
    }

    memcpy(msg, &framehead, FRAMEHEAD_LEN);
    memcpy(msg + FRAMEHEAD_LEN, &data_operate, UI_DATA_OPERATE_LEN);
    memcpy(msg + FRAMEHEAD_LEN + UI_DATA_OPERATE_LEN, Graph, GRAPH_DATA_LEN);

    Append_CRC16_Check_Sum(msg, ALL_GRAPH_LEN);
  	HAL_UART_Transmit_DMA(&REFEREE_USART,msg,ALL_GRAPH_LEN);
//  	uart4_dma_send(msg, ALL_GRAPH_LEN); 这里用发送api
    //DMA_printf(DMA1_Stream4, UART4, msg, ALL_GRAPH_LEN);
    UI_Seq++; //增加包序号，确保每个发送的命令帧具有唯一的包序号
    vTaskDelay(100);
}

//只渲染一个字符串
void My_Char_Refresh(String_Data string)
{
    Referee_n::RefereeData_t *referee =& (Referee_n::referee_c::GetInstance()->referee_data_);
    if (!referee) return; // 空指针保护
    static uint8_t msg[ALL_STRING_LEN];
    UI_Packhead framehead;
    framehead.SOF = UI_SOF;
    framehead.Data_Length = UI_DATA_OPERATE_LEN + STRING_DATA_LEN;
    framehead.Seq = UI_Seq;
    framehead.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&framehead, 4, 0xff);
    framehead.CMD_ID = 0x0301;

    UI_Data_Operate data_operate;
    data_operate.Data_ID = UI_Data_ID_DrawChar;
    data_operate.Sender_ID = referee->Robot_Status.robot_id ;
    if (data_operate.Sender_ID == UI_Data_RobotID_BStandard1) {
        data_operate.Receiver_ID = UI_Data_CilentID_BStandard1;
    } else if (data_operate.Sender_ID == UI_Data_RobotID_RStandard1) {
        data_operate.Receiver_ID = UI_Data_CilentID_RStandard1;
    } else if (data_operate.Sender_ID == UI_Data_RobotID_BStandard2) {
        data_operate.Receiver_ID = UI_Data_CilentID_BStandard2;
    } else if (data_operate.Sender_ID == UI_Data_RobotID_RStandard2) {
        data_operate.Receiver_ID = UI_Data_CilentID_RStandard2;
    } else if (data_operate.Sender_ID == UI_Data_RobotID_BStandard3) {
        data_operate.Receiver_ID = UI_Data_CilentID_BStandard3;
    } else if (data_operate.Sender_ID == UI_Data_RobotID_RStandard3) {
        data_operate.Receiver_ID = UI_Data_CilentID_RStandard3;
    }
		
		string.Graph_Control.end_angle = strlen(string.show_Data);
	//计算字符串string.show_Data的长度，并将其赋值给string.Graph_Control.end_angle。这个值表示字符串数据的结束位置
		memset(string.show_Data + string.Graph_Control.end_angle, 0, STRING_DATA_LEN - string.Graph_Control.end_angle);
	/*将字符串数据中从string.Graph_Control.end_angle位置开始的剩余部分（即未使用的部分）填充为0。
	这样做是为了确保字符串数据的长度达到STRING_DATA_LEN的要求，并且未使用的部分被清零。这样做是为了避免发送过多的无效数据*/
    memcpy(msg, &framehead, FRAMEHEAD_LEN);
    memcpy(msg + FRAMEHEAD_LEN, &data_operate, UI_DATA_OPERATE_LEN);
    memcpy(msg + FRAMEHEAD_LEN + UI_DATA_OPERATE_LEN, &string, STRING_DATA_LEN);

    Append_CRC16_Check_Sum(msg, ALL_STRING_LEN);
	HAL_UART_Transmit_DMA(&REFEREE_USART,msg,ALL_STRING_LEN);
//	uart4_dma_send(msg, ALL_STRING_LEN);这里用发送api
    UI_Seq++;
    vTaskDelay(10);
}

void Auto_sentry_cmd_Send(uint32_t Send)
{
    Referee_n::RefereeData_t *referee =& (Referee_n::referee_c::GetInstance()->referee_data_);
    if (!referee) return; // 空指针保护    
    static uint8_t msg[ALL_AUTO_LEN];
    UI_Packhead framehead;
    framehead.SOF = UI_SOF;
    framehead.Data_Length = UI_DATA_OPERATE_LEN + Auto_sentry_LEN;
    framehead.Seq = UI_Seq;
    framehead.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&framehead, 4, 0xff);
    framehead.CMD_ID = 0x0301;

    UI_Data_Operate data_operate;
    data_operate.Data_ID = 0x0120;
    data_operate.Sender_ID = referee->Robot_Status.robot_id ;
    data_operate.Receiver_ID = 0x8080;
 
	/*将字符串数据中从string.Graph_Control.end_angle位置开始的剩余部分（即未使用的部分）填充为0。
	这样做是为了确保字符串数据的长度达到STRING_DATA_LEN的要求，并且未使用的部分被清零。这样做是为了避免发送过多的无效数据*/
    memcpy(msg, &framehead, FRAMEHEAD_LEN);
    memcpy(msg + FRAMEHEAD_LEN, &data_operate, UI_DATA_OPERATE_LEN);
    memcpy(msg + FRAMEHEAD_LEN + UI_DATA_OPERATE_LEN, &Send, Auto_sentry_LEN);

    Append_CRC16_Check_Sum(msg, ALL_AUTO_LEN);
	Referee_Send_Frame(msg, ALL_AUTO_LEN);
    UI_Seq++;
}

void Auto_Robot_Path_Send(uint8_t i,uint16_t startx,uint16_t starty,int8_t x[49],int8_t y[49],uint16_t id)
{
    static uint8_t msg[ALL_Path_LEN];
    UI_Packhead framehead;
    framehead.SOF = UI_SOF;
    framehead.Data_Length = Path_Data_LEN;
    framehead.Seq = UI_Seq;
    framehead.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&framehead, 4, 0xff);
    framehead.CMD_ID = 0x0307;
	
    memcpy(msg, &framehead, FRAMEHEAD_LEN);
//    memcpy(msg + FRAMEHEAD_LEN,&Send,Path_Data_LEN);

    memcpy(msg + FRAMEHEAD_LEN, &i,1);
    memcpy(msg + FRAMEHEAD_LEN + 1, &startx,2);
    memcpy(msg + FRAMEHEAD_LEN + 3, &starty,2);
    memcpy(msg + FRAMEHEAD_LEN + 5, x,49);
    memcpy(msg + FRAMEHEAD_LEN + 54,y,49);	  
    memcpy(msg + FRAMEHEAD_LEN + 103, &id,2);

    Append_CRC16_Check_Sum(msg,ALL_Path_LEN);
    Referee_Send_Frame(msg, ALL_Path_LEN);

    UI_Seq++;
}

