//----------------------------------------------------------------------------
// *** Copyright 2026, levo as an unpublished work. ***
//                        All rights reserved      
// 
// This code may not be copied, disclosed, distributed, or otherwise used  
// without the express written consent of levo
// 
// 
//----------------------------------------------------------------------------
//
//      Filename: levo_display.cpp
//          Date: Wed 23 Dec 2026 07:23:10 PM CST
// Last Modified: Mon 28 Dec 2026 04:15:37 PM CST
//         Title: 
//        Author: Daniel Morelli,,,
//     Revisions: 1.0
//----------------------------------------------------------------------------
//----------------------------------------------------------------------------
//   Description: 
//
//----------------------------------------------------------------------------

// [BEGIN lopaka generated]
#include <U8g2lib.h>
extern U8G2_ST7305_300X400_F_4W_HW_SPI u8g2;

#include "Seven_Segment_20.h"
#include "Seven_Segment_80.h"
const char* assist_level_val_text = "ECON";
const char* assist_percent_val_text = "100";
int assist_pwr_meter_w = 154;
int batt_fill_w = 59;
const char* batt_percent_val_text = "100";
const char* cadence_val_text = "000";
int line5_x2 = 390;
int motor_pwr_meter_h = 114;
int motor_pwr_meter_y = 57;
const char* motor_pwr_val_text = "250";
const char* odm_val_text = "00000.0";
int rider_pwr_meter_h = 114;
int rider_pwr_meter_y = 57;
const char* rider_pwr_val_text = "250";
const char* speed_val_text = "00";
const char* volt_val_text = "36.0";
const char* odm_label_text = "ODM";
const char* cadence_label_text = "CADENCE";

static void drawBoldStr(u8g2_uint_t x, u8g2_uint_t y, const char* s) {
  u8g2.drawStr(x, y, s);
  u8g2.drawStr(x + 1, y, s);
  u8g2.drawStr(x, y + 1, s);
}

void drawScreen_1(void) {
    u8g2.setFontMode(1);
    u8g2.setBitmapMode(1);
    // batt_box
    u8g2.drawFrame(7, 7, 65, 16);
    // batt_tip
    u8g2.drawFrame(72, 10, 6, 10);
    // batt_fill
    u8g2.drawBox(10, 9, batt_fill_w, 12);
    // motor_pwr_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(50 - u8g2.getStrWidth(motor_pwr_val_text), 196, motor_pwr_val_text);
    // motor_text
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(12, 52, "MOTOR");
    // batt_percent_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(90, 21, batt_percent_val_text);
    // motor_pwr_box
    u8g2.drawFrame(12, 54, 60, 120);
    // rider_pwr_box
    u8g2.drawFrame(318, 54, 60, 120);
    // rider_text
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(318, 52, "RIDER");
    // rider_pwr_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(360 - u8g2.getStrWidth(rider_pwr_val_text), 198, rider_pwr_val_text);
    // line1
    u8g2.drawLine(10, 230, 90, 230);
    // odm_text
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(25, 260, odm_label_text);
    // odm_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(12, 280, odm_val_text);
    // assist_level_val
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(164, 260, assist_level_val_text);
    // speed_val
    u8g2.setFont(Seven_Segment_80);
    u8g2.drawStr(220 - u8g2.getStrWidth(speed_val_text), 146, speed_val_text);
    // assit_box
    u8g2.drawFrame(120, 200, 160, 25);
    // speed_text
    u8g2.setFont(u8g2_font_profont29_tr);
    u8g2.drawStr(162, 184, "SPEED");
    // line3
    u8g2.drawLine(110, 190, 290, 190);
    // assist_pwr_meter
    u8g2.drawBox(123, 203, assist_pwr_meter_w, 18);
    // volt_text
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(264, 21, "VOLTS:");
    // volt_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(342, 21, volt_val_text);
    // assist_percent_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(172, 280, assist_percent_val_text);
    // line2
    u8g2.drawLine(90, 230, 110, 190);
    // line5
    u8g2.drawLine(310, 230, line5_x2, 230);
    // line4
    u8g2.drawLine(310, 230, 290, 190);
    // mph_text
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(222, 146, "mph");
    // assist_percent_text
    u8g2.setFont(u8g2_font_timR14_tr);
    u8g2.drawStr(198, 280, "%");
    // batt_percent_text
    u8g2.drawStr(117, 22, "%");
    // motor_w_text
    u8g2.drawStr(52, 196, "w");
    // rider_w_text
    u8g2.drawStr(362, 198, "w");
    // motor_pwr_meter
    u8g2.drawBox(15, motor_pwr_meter_y, 54, motor_pwr_meter_h);
    // cadence_text
    u8g2.setFont(u8g2_font_profont22_tr);
    u8g2.drawStr(307, 260, cadence_label_text);
    // cadence_val
    u8g2.setFont(Seven_Segment_20);
    drawBoldStr(320, 280, cadence_val_text);
    // rpm_text
    u8g2.setFont(u8g2_font_timR14_tr);
    u8g2.drawStr(354, 282, "rpm");
    // rider_pwr_meter
    u8g2.drawBox(321, rider_pwr_meter_y, 54, rider_pwr_meter_h);
}
// [END lopaka generated]

