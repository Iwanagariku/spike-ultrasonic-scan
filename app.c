#include "kernel_cfg.h"
#include "app.h"
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <serial/newlib.h>

#include <spike/pup/motor.h>
#include <spike/pup/forcesensor.h>
#include <spike/pup/ultrasonicsensor.h>
#include <spike/hub/imu.h>
#include <spike/hub/display.h>

/* ポート定義(実機の接続に合わせて変更すること) */
static const pbio_port_id_t left_motor_port        = PBIO_PORT_ID_B;
static const pbio_port_id_t right_motor_port       = PBIO_PORT_ID_A;
static const pbio_port_id_t force_sensor_port      = PBIO_PORT_ID_D;
static const pbio_port_id_t ultrasonic_sensor_port = PBIO_PORT_ID_F;

/* その場旋回のパワー(左右逆符号で回転する) */
#define SPIN_POWER        (45)

/* 走査を終了する回転角度(スタートから何度回転したら止めるか) */
#define SCAN_ANGLE_DEG    (360.0f)

/* サンプリング周期 [usec] */
#define SAMPLE_INTERVAL   (40 * 1000) /* 40msec */

/* USBシリアルへのCSV出力は毎サンプルではなく、この回数に1回だけ行う(fprintfの負荷を減らしディスプレイ更新を軽くするため) */
#define SERIAL_LOG_DIVIDER (3)

/* ハブディスプレイは5x5なので、360度を5方向(72度ずつ)に分割して棒グラフ表示する */
#define NUM_SECTORS       (5)
#define SECTOR_WIDTH_DEG  (SCAN_ANGLE_DEG / NUM_SECTORS)

/* 棒グラフの高さに変換する際の距離レンジ[cm](これより近いと5段,遠いと0段) */
#define BAR_NEAR_CM       (5)
#define BAR_FAR_CM        (40)

/* 距離[mm] -> 棒グラフの高さ(0〜5段, 近いほど高い) に変換 */
static uint8_t distance_to_bar_height(int32_t distance_mm) {
  if (distance_mm < 0) {
    return 0; /* 読み取りエラー */
  }
  int32_t cm = distance_mm / 10;
  if (cm <= BAR_NEAR_CM) {
    return 5;
  }
  if (cm >= BAR_FAR_CM) {
    return 0;
  }
  return (uint8_t)(5 - ((cm - BAR_NEAR_CM) * 5) / (BAR_FAR_CM - BAR_NEAR_CM));
}

/* chart[row][col]の指定列を、高さheight段の棒に書き換える(row=0が最上段) */
static void set_bar_column(uint8_t chart[5][5], int col, uint8_t height) {
  for (int row = 0; row < 5; row++) {
    chart[row][col] = (row >= (5 - (int)height)) ? 100 : 0;
  }
}

/* メインタスク(起動時にのみ関数コールされる) */
void main_task(intptr_t unused) {
  /* 明示的にUSBシリアルへの出力ストリームを開く(printf直書きだとUSBに出ないことがあるため) */
  FILE *fp = serial_open_newlib_file(SIO_USB_PORTID);

  fprintf(fp, "+-------------------------------------------+\n");
  fprintf(fp, "|   Ultrasonic Scan (heading vs distance)    |\n");
  fprintf(fp, "+-------------------------------------------+\n");

  /* デバイスの取得 */
  pup_motor_t  *left_motor        = pup_motor_get_device(left_motor_port);
  pup_motor_t  *right_motor       = pup_motor_get_device(right_motor_port);
  pup_device_t *force_sensor      = pup_force_sensor_get_device(force_sensor_port);
  pup_device_t *ultrasonic_sensor = pup_ultrasonic_sensor_get_device(ultrasonic_sensor_port);

  /* モータの初期化(2輪とも正のパワーで前進する向きに揃える) */
  pup_motor_setup(left_motor,  PUP_DIRECTION_COUNTERCLOCKWISE, true);
  pup_motor_setup(right_motor, PUP_DIRECTION_CLOCKWISE,        true);

  /* IMUの初期化。is_ready()(静止キャリブレーション完了)待ちはハングの原因になるためスキップし、
     短い固定待機だけで先に進む(headingの精度はやや落ちる可能性がある) */
  fprintf(fp, "Initializing IMU (skipping calibration wait)...\n");
  hub_imu_init();
  dly_tsk(500 * 1000); /* 500msec: 初期化が走り始めるのを待つだけの最小限の待機 */

  /* 各方向(セクタ)で観測した最短距離[mm]。まだ未観測ということが分かるよう大きい値で初期化 */
  int32_t sector_min_distance_mm[NUM_SECTORS];
  uint8_t chart[5][5]; /* ハブディスプレイに表示する棒グラフ(輝度0〜100) */
  for (int i = 0; i < NUM_SECTORS; i++) {
    sector_min_distance_mm[i] = 1000000;
  }
  for (int row = 0; row < 5; row++) {
    for (int col = 0; col < 5; col++) {
      chart[row][col] = 0;
    }
  }
  hub_display_off();

  /* フォースセンサーが押下されるまで待機 */
  fprintf(fp, "Press force sensor to start scanning...\n");
  while (!pup_force_sensor_touched(force_sensor)) {
    dly_tsk(10 * 1000);
  }

  /* 走査開始時にheadingを0度にリセット */
  hub_imu_reset_heading();

  fprintf(fp, "SCAN_START\n");
  fprintf(fp, "heading_deg,distance_mm\n");

  /* その場で旋回開始(左右のモータに逆向きのパワーを与える) */
  pup_motor_set_power(left_motor,  SPIN_POWER);
  pup_motor_set_power(right_motor, -SPIN_POWER);

  /* SCAN_ANGLE_DEG分だけ回転するまで、heading と 距離を記録し続ける */
  uint32_t sample_count = 0;
  while (1) {
    float   heading  = hub_imu_get_heading();
    int32_t distance = pup_ultrasonic_sensor_distance(ultrasonic_sensor);

    /* CSV形式(度, mm)でUSBシリアルにも出力(PCでの後解析用)。負荷軽減のため間引く */
    if ((sample_count % SERIAL_LOG_DIVIDER) == 0) {
      fprintf(fp, "%.1f,%ld\n", heading, (long)distance);
    }
    sample_count++;

    /* headingが属するセクタ(方向)を求め、そのセクタの最短距離を更新したらハブ表示も更新する */
    int sector = (int)(fabsf(heading) / SECTOR_WIDTH_DEG);
    if (sector >= NUM_SECTORS) {
      sector = NUM_SECTORS - 1;
    }
    if (distance >= 0 && distance < sector_min_distance_mm[sector]) {
      sector_min_distance_mm[sector] = distance;
      set_bar_column(chart, sector, distance_to_bar_height(distance));
      hub_display_image((uint8_t*)chart);
    }

    if (fabsf(heading) >= SCAN_ANGLE_DEG) {
      break;
    }

    dly_tsk(SAMPLE_INTERVAL);
  }

  /* モータを停止 */
  pup_motor_stop(left_motor);
  pup_motor_stop(right_motor);

  fprintf(fp, "SCAN_END\n");
  fprintf(fp, "Scan complete. Result is shown as a bar chart on the hub display.\n");
  fprintf(fp, "(column = direction / 72deg sector, taller bar = closer object)\n");

  /* 完成した棒グラフはハブディスプレイに表示したままにする */

  /* タスク終了(この行には到達しない) */
  ext_tsk();
}
