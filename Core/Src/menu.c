#include "menu.h"

static unsigned char menu_items[MENU_ITEM_NUM][MENU_ITEM_LEN + 1] = {
    MENU_ITEM_LIST};

// 滚动窗口的第一项，保证选中项始终可见
static uint8_t Menu_Top(uint8_t item)
{
    return (item < MENU_ROWS - 1) ? 0 : item - (MENU_ROWS - 2);
}

// 重绘整个菜单
static void Menu_Draw(uint8_t item)
{
    uint8_t top = Menu_Top(item);
    uint8_t i;

    OLED_Clear();
    for (i = 0; i < MENU_ROWS - top + 1; i++)
    {
        OLED_ShowString(8, i * 24, menu_items[top + i]);
    }
    OLED_ShowString(0, (item - top) * 24, ">");
    OLED_Refresh();
}

// 仅移动光标，窗口未滚动时使用
static void Menu_MoveCursor(uint8_t old_item, uint8_t new_item)
{
    uint8_t old_row = old_item - Menu_Top(old_item);
    uint8_t new_row = new_item - Menu_Top(new_item);

    OLED_ClearBlock(0, old_row * 24, 7, old_row * 24 + 23);
    OLED_ShowString(0, new_row * 24, ">");
    OLED_Refresh();
}

// 执行菜单项对应的功能
static void Menu_Action(uint8_t item)
{
    switch (item)
    {
    case 0:
        item0();
        break;
    case 1:
        item1();
        break;
    case 2:
        item2();
        break;
    case 3:
        item3();
        break;
    case 4:
        item4();
        break;
    case 5:
        item5();
        break;
    case 6:
        item6();
        break;
    case 7:
        item7();
        break;
    }
}

void Menu_Run(void)
{
    uint8_t item = 0; // 当前选中项
    uint8_t item_old; // 按键前的选中项
    uint8_t key;      // 本次扫描到的按键

    Menu_Draw(item);

    while (1)
    {
        key = Key_Scan();
        if (key == 0)
            continue;

        item_old = item;
        if (key & KEY1_Scan)
        {
            item = (item + 1) % MENU_ITEM_NUM;
        }
        else if (key & KEY0_Scan)
        {
            item = (item == 0) ? MENU_ITEM_NUM - 1 : item - 1;
        }
        else if (key & KEY_WKUP_Scan)
        {
            OLED_Clear();
            OLED_ShowString(8, 24, menu_items[item]);
            OLED_Refresh();

            Menu_Action(item);
            Menu_Draw(item);
        }

        if (item != item_old)
        {
            if (Menu_Top(item) != Menu_Top(item_old))
                Menu_Draw(item);
            else
                Menu_MoveCursor(item_old, item);
        }
    }
}

// 菜单功能项占位：弱定义，可在其他文件中覆盖实现
__WEAK void item0(void) {}
__WEAK void item1(void) {}
__WEAK void item2(void) {}
__WEAK void item3(void) {}
__WEAK void item4(void) {}
__WEAK void item5(void) {}
__WEAK void item6(void) {}
__WEAK void item7(void) {}
