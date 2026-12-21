#ifndef __RM_CILENT_UI_H__
#define __RM_CILENT_UI_H__

#ifdef __cplusplus
extern "C" {
#endif

    #include "stdarg.h"
    #include "stm32h7xx_hal.h"
    #include "ui_task.h"
    

#ifdef __cplusplus
}
#endif



#define Robot_ID UI_Data_RobotID_BStandard2   //蓝方标准机器人2的ID
#define Cilent_ID UI_Data_CilentID_BStandard2 //蓝方标准机器人2操作手的角色设置


#pragma pack(1) //编译指示符，它告诉编译器按照1字节对齐方式对结构体进行内存对齐

#define NULL 0
#define __FALSE 100

/****************************开始标志*********************/
#define UI_SOF 0xA5
/****************************CMD_ID数据********************/
#define UI_CMD_Robo_Exchange 0x0301
/****************************内容ID数据********************/
#define UI_Data_ID_Del 0x100
#define UI_Data_ID_Draw1 0x101
#define UI_Data_ID_Draw2 0x102
#define UI_Data_ID_Draw5 0x103
#define UI_Data_ID_Draw7 0x104
#define UI_Data_ID_DrawChar 0x110
/****************************红方机器人ID********************/
#define UI_Data_RobotID_RHero 1
#define UI_Data_RobotID_REngineer 2
#define UI_Data_RobotID_RStandard1 3
#define UI_Data_RobotID_RStandard2 4
#define UI_Data_RobotID_RStandard3 5
#define UI_Data_RobotID_RAerial 6
#define UI_Data_RobotID_RSentry 7
#define UI_Data_RobotID_RRadar 9
/****************************蓝方机器人ID********************/
#define UI_Data_RobotID_BHero 101
#define UI_Data_RobotID_BEngineer 102
#define UI_Data_RobotID_BStandard1 103
#define UI_Data_RobotID_BStandard2 104
#define UI_Data_RobotID_BStandard3 105
#define UI_Data_RobotID_BAerial 106
#define UI_Data_RobotID_BSentry 107
#define UI_Data_RobotID_BRadar 109
/**************************红方操作手ID************************/
#define UI_Data_CilentID_RHero 0x0101
#define UI_Data_CilentID_REngineer 0x0102
#define UI_Data_CilentID_RStandard1 0x0103
#define UI_Data_CilentID_RStandard2 0x0104
#define UI_Data_CilentID_RStandard3 0x0105
#define UI_Data_CilentID_RAerial 0x0106
/***************************蓝方操作手ID***********************/
#define UI_Data_CilentID_BHero 0x0165
#define UI_Data_CilentID_BEngineer 0x0166
#define UI_Data_CilentID_BStandard1 0x0167
#define UI_Data_CilentID_BStandard2 0x0168
#define UI_Data_CilentID_BStandard3 0x0169
#define UI_Data_CilentID_BAerial 0x016A
/***************************删除操作***************************/
#define UI_Data_Del_NoOperate 0
#define UI_Data_Del_Layer 1
#define UI_Data_Del_ALL 2
/***************************图形配置参数__图形操作********************/
#define UI_Graph_ADD 1
#define UI_Graph_Change 2
#define UI_Graph_Del 3
/***************************图形配置参数__图形类型********************/
#define UI_Graph_Line 0      //直线
#define UI_Graph_Rectangle 1 //矩形
#define UI_Graph_Circle 2    //整圆
#define UI_Graph_Ellipse 3   //椭圆
#define UI_Graph_Arc 4       //圆弧
#define UI_Graph_Float 5     //浮点型
#define UI_Graph_Int 6       //整形
#define UI_Graph_Char 7      //字符型
/***************************图形配置参数__图形颜色********************/
#define UI_Color_Main 0 //红蓝主色
#define UI_Color_Yellow 1
#define UI_Color_Green 2
#define UI_Color_Orange 3
#define UI_Color_Purplish_red 4 //紫红色
#define UI_Color_Pink 5
#define UI_Color_Cyan 6 //青色
#define UI_Color_Black 7
#define UI_Color_White 8

#define FRAMEHEAD_LEN 7         //帧头数据的字节长度
#define UI_DATA_OPERATE_LEN 6   //操作定义帧的字节长度
#define GRAPH_DATA_LEN 15       //图形数据的字节长度
#define STRING_DATA_LEN 45      //字符串数据的字节长度
#define ALL_GRAPH_LEN 30        //所有图形数据的字节长度
#define ALL_STRING_LEN 60       //所有字符串数据的字节长度

#define ALL_AUTO_LEN 19
#define ALL_Path_LEN 114

#define Auto_sentry_LEN 4      //哨兵自主决策字节长度
#define Path_Data_LEN 105      //哨兵路径显示字节长度



typedef struct
{
    uint8_t SOF;          //起始字节,固定0xA5
    uint16_t Data_Length; //帧数据长度
    uint8_t Seq;          //包序号
    uint8_t CRC8;         //CRC8校验值
    uint16_t CMD_ID;      //命令ID
} UI_Packhead;       //帧头

typedef struct
{
    uint16_t Data_ID;     //内容ID
    uint16_t Sender_ID;   //发送者ID
    uint16_t Receiver_ID; //接收者ID
} UI_Data_Operate;   //操作定义帧

typedef struct
{
    uint8_t Delete_Operate; //删除操作
    uint8_t Layer;          //删除图层
} UI_Data_Delete;      //删除图层帧

//在结构体成员中，冒号（:）用于指定成员的位域（bit-field）。位域允许将结构体成员的大小精确地指定为特定数量的位数

//存储浮点型数据相关的图形信息
typedef struct
{
    uint8_t graphic_name[3];   //存储图形的名称或标识符
    uint32_t operate_tpye : 3; //图形的操作类型
    uint32_t graphic_tpye : 3; //图形的类型
    uint32_t layer : 4;        //图形的图层
    uint32_t color : 4;        //图形的颜色
    uint32_t start_angle : 9;  //图形的起始角度
    uint32_t end_angle : 9;    //图形的结束角度
    uint32_t width : 10;       //图形的宽度
    uint32_t start_x : 11;     //图形的起始点的 X 坐标
    uint32_t start_y : 11;     //图形的起始点的 Y 坐标
    int graph_Float; //浮点数据
} Float_Data;

//存储一般图形的信息
typedef struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11; //图形数据
} Graph_Data;   //

typedef struct
{
    Graph_Data Graph_Control;
    char show_Data[30];
} String_Data; //打印字符串数据



void UI_Delete(uint8_t Del_Operate, uint8_t Del_Layer);
void Line_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y);
// int UI_ReFresh(int cnt, ...);
// unsigned char Get_CRC8_Check_Sum_UI(unsigned char *pchMessage, unsigned int dwLength, unsigned char ucCRC8);
// uint16_t Get_CRC16_Check_Sum_UI(uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);
void Circle_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t Graph_Radius);
void Rectangle_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y);
void Float_Draw(Float_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Digit, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, float Graph_Float);
void Char_Draw(String_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, const char *Char_Data);
void Arc_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_StartAngle, uint32_t Graph_EndAngle, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t x_Length, uint32_t y_Length);

void Auto_sentry_cmd_Send(uint32_t Send);
void Auto_Robot_Path_Send(uint8_t i,uint16_t startx,uint16_t starty,int8_t x[49],int8_t y[49],uint16_t id);
// void test(void);

// extern void ui_client(char *char_data);
//只渲染一个图形(简化代码)
extern void My_Graph_Refresh(Graph_Data *Graph);
extern void My_Char_Refresh(String_Data string);
#endif
