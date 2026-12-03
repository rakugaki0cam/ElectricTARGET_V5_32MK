/*******************************************************************************
 * Electric TARGET #2 V5
 *      PIC32MK0512MCJ064  3.3V  120MHz
 *          Xtal 8MHz       2nd Xtal 32.768kHz
 * 
 * V5   2号機
 *      マイク5個
 *      Comparator: 5 used
 *      InputCapture: 5 used
 *      データはI2Cマスターとして、ESP32S3(7"LCD Yellow board)　slaveへ送信
 * 
 *      5つのセンサから、3つのセンサを選んで座標を計算 -> 10とおりの結果
 *      センサ1を抜いた時の結果は4とおり -> 4点のばらつきを計算。
 *      同様にセンサ2を抜いた時のばらつき、
 *      。。。センサ5を抜いた時のばらつき、
 *      の5とおりのうちの一番ばらつきが小さいものを採用する。
 * 
 * DEBUGGer: 9600bps　-> 115200bps (2024.01.17 ~)
 * タマモニ有線のため　また9600bpsへ (2024.02.25 ~)
 *                 また -> 115200bpsに (2024.02.28 ~)
 *
 * 
 * Main.c
 * 
 * 2023.12.17
 *  
 * 2023.12.20   v0.10   USB充電時の長押しオフに見えるようにスリープモードを設定
 * 2023.12.24   v0.12   I2Cの修正、バッテリーと充電時スリープ機能の整理
 * 2023.12.24   v0.13   ESP32からの読み出し用関数
 * 2024.01.03   v0.14   BMP280気温気圧センサ追加
 *                       Compiler optimization level -0  for DEBUG
 * 2024.01.06   v0.20   電源まわり完了　(espスリープ)
 * 2024.01.08   v0.21   コンパレータ入力　測定部の修正
 * 2024.01.12   v0.22   分散の計算。ばらつき最小グループを採用。
 * 2024.01.14   v0.23   正面LEDインジケータのためI2C I/Oエキスパンダ追加。
 * 2024.01.17   v0.24   マトLCDへの表示成功。UARTデバッガ出力を9600->115200bpsへ
 * 2024.01.19   v0.25   Harmony -> MCCへ
 * 2024.01.20   v0.30   計算間違い修正　z[1]のところz[0]と間違えていたためccが900ほど違っていて計算座標がずれていた。(1号機_V4も修正済み)
 * 2024.01.21   v0.31   フルデバッグモード..計算経過を追加
 * 2024.01.21   v0.40   センサ3個が一直線に並んでいる時(e=0)の計算式を追加。
 * 2024.01.27   v0.41   センサ一直線の時x0が2つ求まるので、判定式を追加。センサ1の球r#1+r0の長さがほぼ(x0,y0)と(x#1,y#1)の距離に等しい、ことから差が小さい方を選択する。
 * 2024.01.30   v0.50   整理整頓
 * 2024.02.25   v0.51   有線部分の作成:
 *                       ブランチv051-wired-connect
 * 2024.02.25   v0.52   有線接続の時、ターゲットオフセット分をタマモニへのデータに加算しなくてはいけない。(オフセットデータを持っていない)
 *                       有線接続の時、タマモニからのターゲットコマンド(UART)を解釈してESPへI2Cコマンドで送る。
 *                       通信不良はタマモニのエラッタのせいだった。対策の配線が間違っていた。
 * 2024.02.28   v0.53   タマモニ有線接続&DEBUGger 　　9600bps -> 115200bps
 * 2024.03.10   v0.55   PT1_ESP (センサ1 ESP-NOW無線より) --> EXT2/PT1_ESP
 *                       VideoSYNC --> CLC2 CLC3ENで　有線と無線(OCMP PWM)切り替え  
 * 2024.03.12   v0.56   pt1 無線の時の遅れ時間測定 PT1_DELAY_TEST
 * 2024.03.13   v0.57   OCMP(PWM)テスト
 * 2024.03.14   v0.58d  videoSYNC デバッグ サブルーチン化 ファイル分離 PT1玉発射検出
 * 2024.03.15   v0.59   PT1タイムアウト処理、videoSYNCタイムアウト処理
 * 2024.03.16   v0.60   PT1ESP無線接続時の遅れ時間測定 PT1_DELAY_TEST
 * 2024.03.17   v0.61   PT1接続先データをESP32へI2C送信。(コマンドレジスタ追加) 
 * 2024.03.17   v0.61b  branch [v051_wired_connect] --> masterへmerge 　-ab20a599b4
 * 2024.03.18           includefileがエディット中に効かない件
 *                      config-default-xc32-gcc-preprocessing and make-include directoriesに  /Application/microchip/xc32/v4.35/pic32mx/include と /include/proc  と /include/musi を追加
 * 2024.05.05   v0.62   z方向オフセット22mm (本体を突っ張り棒で固定)
 * 2024.05.25   v0.63   充電スリープ時にシンクLEDが点滅してしまうことがあるののフィクス。
 * 2024.08.16   v0.64   EXTINT3/PT1入力信号をPT1_INT出力(フォールエッジ)してESP32へ送る。[10P-3]　--> これに伴い、PT1_DELAY_TESTを廃止
 * 2024.08.23   v0.65   EXTINT3/PT1入力信号をそのままESP32へも並列に接続。[10P-3]
 * 2024.08.25   v0.66   軟質エンビ板を伝わる時間が符号逆だったよう。
 * 2024.08.30   v0.67   I2C　レジスタアドレス変更
 * 2024.08.31   v0.68   タマモニ#3仕様変更により有線での着弾データ送信をやめる。タマモニからの有線コマンドも廃止。
 * 2024.08.31   v0.69   タマモニ有線データ出力をやめたらESPが着弾データを受け取れなくなった。
 *                      ESPへのI2C送信が終わった後に他のデータが出されてしまうようで、300msディレイを入れたところ良い動作となった。I2Cのデータはすぐにメモリに収納させないといけないよう。
 * 
 * 2026.04.27   v0.70   座標計算がエラーの時、x、yを999にする。（今までは検算のためそのままにしていた）
 *                      測定値の選別の際、分散が一番小さいグループを選べていなかった。順位づけのところのバグを修正。周辺部の誤差が大きくなるところの座標データ選別ができるようになった。
 * 2026.04.28   v0.71   座標エラーのときにx,yともに999.99を出力(measureMain()の途中リターン前にcalcResult.に代入)
 * 2026.06.03   v0.72   コンパレータ遅れ補正の計算値が計算順序が後の方になっていて反映されていなかった?
 * 2026.08.18   v0.80   iP5306起動時のプルアップ確保するためI2Cレベルコンバータをオフする。FXMA2102 OEピン　H:Enable, L:Disable
 * 2026.08.23   v0.81   PCF8574 IOエキスパンダをマルチマスタ対応に。
 * 2026.12.03   v0.82   shiftJIS -> UTF-8 変換
 * 
 * 
 * 
 * BUG ----------------------
 *  周辺部の精度が低い。計算方法の見直し
 * 
 * 
 * 
 */

//#include <xc.h> ///////////
#include "header.h"


//debug
#define FULL_DEBUG_MODE_no
#ifdef  FULL_DEBUG_MODE
debugger_mode_sour_t    debuggerMode = FULL_DEBUG;
#else
debugger_mode_sour_t    debuggerMode = NONE;
#endif


//Global
uint16_t        ringPos = 0;            //ログデータポインタ
uint8_t         sensorCnt;              //センサ入力順番のカウント  ////////////////////////
float           targetY0Offset = 0;     //ターゲットYオフセット
volatile pt1con_sor_t    pt1ConnectIs = UNKNOWN; 


//local
const uint8_t fw_ver[] = "0.82";    //firmware version
bool        pt1Esp_Flag = 0;        //PT1(無線)割込
bool        pt1_Flag = 0;           //PT1(有線)割込
bool        timer1secFlag = 0;      //RTCC 1秒割込
#define     LED_INDICATE_TIME   3   //+1sec
uint8_t     ledTimer = 0;           //着弾後のLED表示時間


//--- callback ----------------------------------------------------------

void pt1Esp_callback(EXTERNAL_INT_PIN pin, uintptr_t context)
{
    //無線接続の時のPT1入力
    if (pt1ConnectIs == WIRELESS_WIFI)
    {
        TMR2 = 0;
        videoSync_Start();      //PWMスタート
    }
    pt1Esp_Flag = 1;
}


void pt1Lan_callback(EXTERNAL_INT_PIN pin, uintptr_t context)
{
    //有線接続有りのときのPT1入力
    pt1_Flag = 1;
}


void timer1sec_callback(uintptr_t context)
{
    timer1secFlag = 1;
}



//--- main ---------------------------------------------------------------

int main ( void )
{
    uint16_t            videoFps;           //ビデオフレームレート

    //Initialize all modules
    SYS_Initialize ( NULL );
    
    //power on
    IP5306_I2C_EN_Clear();  //iP5306 I2C Disable 起動時I2Cバスから切り離すことでプルアップを確実にしてI2Cモードでの起動を絶対にする。
                            //ESP32S3のI2C SDAに割り当てたGPIO43ピンは起動時にシステムログを出力する。(起動後150msecまでは危険)
    ESP_POWER_Set();        //ESP32 5V LoadSwitch
    ANALOG_POWER_Set();     //Analog 3.3V LDO
    
    //Pin Interrupt
    ICAP1_CallbackRegister(detectSensor1, 0);
    ICAP2_CallbackRegister(detectSensor2, 0);
    ICAP3_CallbackRegister(detectSensor3, 0);
    ICAP4_CallbackRegister(detectSensor4, 0);
    ICAP5_CallbackRegister(detectSensor5, 0);

    //Main SW interrupt INT4
    EVIC_ExternalInterruptCallbackRegister(EXTERNAL_INT_4, mainSwOn_callback, 0);
    EVIC_ExternalInterruptEnable(EXTERNAL_INT_4);
    //PT1_ESP(wifi) interrupt INT2
    EVIC_ExternalInterruptCallbackRegister(EXTERNAL_INT_2, pt1Esp_callback, 0);
    EVIC_ExternalInterruptEnable(EXTERNAL_INT_2);
    //PT1(wired) interrupt INT3
    EVIC_ExternalInterruptCallbackRegister(EXTERNAL_INT_3, pt1Lan_callback, 0);
    EVIC_ExternalInterruptEnable(EXTERNAL_INT_3);
    
    //RTCC1秒ごと割込
    RTCC_CallbackRegister(timer1sec_callback, 0);
    
    //I2C Init
    I2C1_CallbackRegister(MyI2CCallback, 0);    //NULL);
    
    //UART
    uartCommand_Init();
    
    //pwm_test();

    //start up
    CORETIMER_DelayMs(1000);
    
    printf("\n");
    printf("********************\n");
    printf("* electric TARGET  *\n");
    printf("*  #2  PIC32MK     *\n");
    printf("*        ver.%s  *\n", fw_ver);
    printf("********************\n");
#ifdef  FULL_DEBUG_MODE
    printf(">full debug mode\n");
#else
    printf(">no output mode\n");
#endif
    printf("mode change .... R\n");
    printf("target clear ... C\n");
    printf("--- INIT -----------\n");
    
    LED_BLUE_Clear();
    CORETIMER_DelayMs(200);
    LED_BLUE_Set();
    CORETIMER_DelayMs(100);
    LED_BLUE_Clear();
    CORETIMER_DelayMs(200);
    LED_BLUE_Set();
    CORETIMER_DelayMs(100);
    LED_BLUE_Clear();
    
    //I2Cセンサ類初期設定
    ip5306_Init();      //Li-ion Battery charger&booster
    BME280_Init();      //BMP280 temp&pressure
    ESP32slave_Init();  //LCD&WiFi
    PCF8574_Init();     //IOexpander LED
    
    //init OK ERRORの表示・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・・
    
    //comparator DAC
    #define     COMPVTH_DEFAULT 100         //mV   CDAconverter
    uint16_t    compVth = COMPVTH_DEFAULT;
    uint16_t    val_12bit;
    val_12bit = 4096 / 3300 * compVth;
    printf("Vth=%5dmV:%03x(12bit)\n", compVth, val_12bit);
    CDAC2_DataWrite(val_12bit);
    
    //batV init
    batteryVolt(1);    //initialize
    
   //comparator ON
    CMP_1_CompareEnable();
    CMP_2_CompareEnable();
    CMP_3_CompareEnable();
    CMP_4_CompareEnable();
    CMP_5_CompareEnable(); 
    
    //ext int
    EVIC_ExternalInterruptEnable(EXTERNAL_INT_4);
    EVIC_ExternalInterruptEnable(EXTERNAL_INT_2);
    EVIC_ExternalInterruptEnable(EXTERNAL_INT_3);
      
    //video SYNC init
    #define VIDEO_FPS 120   //video flame rate
    //#define VIDEO_FPS 60
    //#define VIDEO_FPS 30
    VIDEO_SYNC_PWM();        //startup - WiFi無線接続
    videoFps = VIDEO_FPS;
    videoSync_Init(videoFps);
    
    printf("--------------------\n");
    printf("\n");
    ////  hardware init complete ///////////////////////////////
    
    //uart buffer clear
    while(UART1_ReceiverIsReady()) 
    {
        UART1_ReadByte();
    }
    
    //connect message
    //uint8_t mes[] = "ESP32 - PIC32 I2C connect OK";
    //ESP32slave_SendMessage(mes);
    
    measureInit();
    clearData(); 
    pt1Esp_Flag = 0;
    pt1_Flag = 0;
    
//**** MAIN LOOP ********************************************** 
    while (true)
    {
        //Maintain state machines of all polled MPLAB Harmony modules.
        SYS_Tasks();
        
        impact();   //着弾処理

        //3秒ごとにタイマーリセット
        if (TMR2 >= 180000000U)    //60MHz x 3sec = 180,000,000count
        {
            TMR2 = 0;       //3秒以上たったらタイマクリア。タイマは4秒までカウント
            videoSync_Stop();
            pt1_Flag = 0;
            pt1Esp_Flag = 0;
        }
            
        if (pt1_Flag)
        {
            printf("PT1 ON\n");
            pt1_Flag = 0;
        }
        
        
        //玉発射を検出していない時
        if (!pt1_Flag && !pt1Esp_Flag)
        { 
            mainSwPush();
            uartComandCheck();
            oneSecRoutine();
        }
        
    }
    /* Execution should not come here during normal operation */
    return (EXIT_FAILURE);
    
}


//  subroutine ///

void impact(void)
{
    //着弾後の処理
    uint8_t             cnt;
    meas_stat_sor_t     measStat;
    static uint16_t     shotCnt = 0;        //ショットカウントは1から。0は入力無し
 
    if (sensorCnt == 0)
    {
        //センサー入力なし
        return;
    }
    
    //着弾
    LED_BLUE_Set();
   
    //測定完了待ち
    #define SENSOR_WAIT_MAX 80  // x 10usec = 800usec  つづいてのセンサー入力信号を待つ時間
    cnt = SENSOR_WAIT_MAX;
    while(cnt > 0)
    {
        CORETIMER_DelayUs(10);
        cnt--;
        if (sensorCnt >= NUM_SENSOR)
        {
            break;
        }
    }
    
    //測定停止
    ICAP1_Disable();
    ICAP2_Disable();
    ICAP3_Disable();
    ICAP4_Disable();
    ICAP5_Disable();        //入力がない場合もあるはずなので止める
    TMR2_Stop();
    videoSync_Stop();       //PWM stop
    impact_PT4_Off();       //着弾センサ出力オフ->ESP経由WiFiでタマモニへいく信号

    //データ処理
    shotCnt++;
    ringPos++;
    if (ringPos > LOG_MEM)
    {
        //ログメモリポインタ制限
        ringPos = 0;
    }

    measStat = measureMain(shotCnt);
    serialPrintResult(shotCnt, measStat, debuggerMode);
    //log_data_make(shot_count);    //////////////////////////////////////////////////////////////////////
            
    //次の測定のための準備
    clearData();
    pt1_Flag = 0;
    pt1Esp_Flag = 0;
    ledTimer = LED_INDICATE_TIME;   //sec
    //消灯までのタイマースタート

    //処理完了
    LED_BLUE_Clear();

}


void oneSecRoutine(void)
{
    static uint8_t  timerCount = 0;         //タイマーカウンタ
    static uint8_t  dataToEsp[4];
    
    if (!timer1secFlag)
    {
        return;
    }
    
    //1秒ごとカウント　0~7
    timerCount++;
    timer1secFlag = 0;
    if (timerCount > 7)
    {
        timerCount = 0;
    } 
    
    switch (timerCount)
    {    //0 ~ 7
        case 0:
            if (POWERSAVING_NORMAL == sleepStat)
            {
                LED_BLUE_Set();
                ESP32slave_SendBatData(dataToEsp);
                LED_BLUE_Clear();
            }
            break;
        case 1:    
            ip5306_ReadStatus(dataToEsp);
        case 3:
            pt1ConnectCheck();
            break;
        case 4:
            break;
        case 7:
            pt1ConnectCheck();
            break;
        default:    //= 1,2,5,6
            if(POWERSAVING_NORMAL == sleepStat)
            {
                BME280_ReadoutSM();
            }
            break;
                
    } 
    
    //着弾表示LED消灯タイマー
    if (ledTimer)
    {
        ledTimer--;
        if (ledTimer <= 0)
        {
            //正面LEDを消灯
            ledLightOff(LED_BLUE | LED_YELLOW | LED_PINK);
        }
    }
      
}


void pt1ConnectCheck(void)
{
    //PT1接続チェック ... LAN or WiFi切り替え
#define WIRED 1     //H:有線 (idle High)
#define WIRELESS 0  //L:無線 (接続なし)

    if (PT1_WIRED_Get() == WIRED)
    {    
        if (pt1ConnectIs == WIRELESS_WIFI)  //前の状態と比較
        { 
            pt1ConnectIs = WIRED_LAN;
            VIDEO_SYNC_Wired();
            ESP32slave_SendPT1Connect((uint8_t)pt1ConnectIs);   //LCDへの表示
            printf("PT1-Hi: Wired LAN\n");
        }
    }
    else
    {
        if (pt1ConnectIs == WIRED_LAN)  //前の状態と比較
        { 
            pt1ConnectIs = WIRELESS_WIFI;
            VIDEO_SYNC_PWM();
            ESP32slave_SendPT1Connect((uint8_t)pt1ConnectIs);   //LCDへの表示
            printf("PT1-Lo: WiFi ESP\n");
        }
    }
}



/*******************************************************************************
 End of File
*/

