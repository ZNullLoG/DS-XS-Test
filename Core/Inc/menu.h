#ifndef __MENU_H
#define __MENU_H

#include "main.h"
#include "key.h"
#include "oled.h"

#define MENU_ITEM_NUM (uint8_t)4  // 菜单项总数
#define MENU_ROWS (uint8_t)3      // 屏幕可显示的行数
#define MENU_ITEM_LEN (uint8_t)14 // 每个菜单项名称的最大字节数

// 菜单项名称：顺序与 menu.c 中的 item0()~item7() 一一对应
#define MENU_ITEM_LIST \
    "1. Posi",         \
        "2. Line",     \
        "3. Auto",     \
        "4. Auto Reset"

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

#endif /* __MENU_H */
