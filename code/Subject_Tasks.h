#ifndef CODE_SUBJECT_TASKS_H_
#define CODE_SUBJECT_TASKS_H_

#include "zf_common_headfile.h"
#include "Shared_Data.h"

/* ================== 科目模式枚举 ================== */
typedef enum
{
    SUBJECT_MODE_1 = 1, // 科目一：高速直线竞速与定距巡航 (冲刺 2.5m/s)
    SUBJECT_MODE_2 = 2, // 科目二：复杂多折线/八字轨迹跟踪 (30秒限时多路标打点)
    SUBJECT_MODE_3 = 3  // 科目三：坡道/单边桥越野与姿态自适应补偿 (纵向俯仰冲坡)
} Subject_Mode_t;

/* ================== 编译期默认科目配置 ================== */
#ifndef DEFAULT_SUBJECT_MODE
#define DEFAULT_SUBJECT_MODE    SUBJECT_MODE_1
#endif

/* ================== 核心管理与执行接口 ================== */
void Subject_Init(Subject_Mode_t mode);
void Subject_Switch(Subject_Mode_t mode);
void Subject_Process(void);

// 各科目独立执行函数
void Subject1_Straight_Run(void);
void Subject2_Track_Run(void);
void Subject3_Ramp_Run(void);

#endif /* CODE_SUBJECT_TASKS_H_ */
