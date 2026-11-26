#ifndef __MENU_H
#define __MENU_H

#include "main.h"
#include "key.h"
#include "oled.h"

#define MENU_ITEM_NUM (uint8_t)5  // 菜单项总数：对应题目的 5 个要求，按顺序
#define MENU_ROWS (uint8_t)3      // 屏幕可显示的行数
#define MENU_ITEM_LEN (uint8_t)14 // 每个菜单项名称的最大字节数

// 菜单项名称：顺序与 menu.c 里的 Menu_Action() 一一对应
//  1. Park : 基本要求(1) 指定 1~6 号车库停车（30s 内）
//  2. Row  : 基本要求(2) 指定 A/B/C 行、找左右空位停车（需超声波，暂未启用）
//  3. Exit : 基本要求(3) 指定车库停车 -> 停稳 5s(LED 常亮) -> 出库到终点处停车
//  4. Auto : 发挥(1) 自动寻找最近空位停车（需超声波，暂未启用）
//  5. Move : 发挥(2) 从某一库位移到另一库位
#define MENU_ITEM_LIST \
    "1. Park",         \
        "2. Row",      \
        "3. Exit",     \
        "4. Auto",     \
        "5. Move"

void Menu_Run(void); // 菜单主循环，进入后不返回

// 菜单功能项：menu.c 中为弱定义占位，可在其他文件中覆盖实现
void item0(void);
void item1(void);
void item2(void);
void item3(void);
void item4(void);
void item5(void);
void item6(void);
void item7(void);

// 任务一（基本要求 1）：指定车库停车，进库停稳即结束（不出库）
void item_task1(void);

#endif /* __MENU_H */
