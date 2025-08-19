//241126_made by TreeSloth: renewal code from avs_orig
//direct working with stm
//working with 2n motor(use 2 pwm ch; control 2 stm ea), 1 multi-valve
//rs232 for multi-way valve control
//use wiringPi for GPOI and wiring, not pigpio
//241203: changed for after order. NEW GUI format
//241220: 마무리작업, 코드 약간 복잡함, main-GUI thread, stm thread, stm thread 구조로 돌아감, 총 3개 thread,
//        thread 동기화 문제로 완벽하게 stop 하는건 구현못했음, 정지시 abort나면서 멈춤
//        처음 input에서 모든 lipid는 합이 100이 되어야함, 총 생산 볼륨으로 맞춰 들어감, 속도는 lipid 1, apu 3으로 고정임
//        rs쓰려했으나 실패함, 아마 elveFlow쪽에서 막아둔듯함, 따라서 ttl로 우회해서 사용함
//250123: peristaltic pump(모터부분 수정, calM 수정함함)
//hardware setting
/*

rs232
stm1
stm2
stm3

stm의 dir는 전부 공유
stm1, stm2은 pwm 공유(dir), stp3, stm4 pwm 공유(dir); 각자 컨트롤은 EN HIGH/LOW

*/
//multi-way valve pseudo
/*
    btn_N trig  -
    여기 좀 봐야함 rs232로 회전 코드 생성인데 좀 다른방식으로 작동하는듯

*/
//autoCode pseudo
/*
    all btn lock
    switch valve from 1~8
    run stm1 for Nsec (rpt)
    run stm1,stm2

 */
//pseudo
/*
all input value -   convert   -   running time mtx  -
btn clicked -   valve run  -   stm run  -   loop    -


func;
gatherer
converter


*/

//10 bit= 1character, 0 ㅁㅁㅁㅁㅁㅁㅁㅁ 1
//Cmd:  / 1 ㅁㅁ \r
//Ans:  / 0 Err ㅁㅁ 0x03 \r 0x0A

#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "main.h"
#include "wiringPi.h"
#include "softPwm.h"
#include "stdio.h"  //add basic ref
#include <string>
#include <iostream>

#include <cstring>


#include <QTextBrowser>
#include <QTextEdit>
#include <bitset>

#include <array>
#include <cstring>
#include <QLCDNumber>

#include <QSerialPort>
#include <QSerialPortInfo>

#include <QApplication>
#include <QTabWidget>
#include <QWidget>
#include <stmCtr.h>
#include <QString>
#include <QDebug>

//#include <WiringSerial.h>     //cannot apply

//asciiSender    : char 하나짜리를 bin 8array 로 변환    ㅁ
//RSsender      :   bin 8array를 9600baud의 output signal 로 출력   ㅁ
//RSreceiver    :   input signal 읽어서 bin 8array 생성
//inputTrans    :   bin 8 array 받아서 뭔소리인지 해석
//rsGo  :   valve 회전해서 얼로가라 1~8, 0은 home position으로 가라
//reportPos :   밸브 포지션 어디인지 신호 receiving
//이후 다수 추가...

/*

go to
home:	/1ZR\r
1:	/1b1R\r
2:	/1b2R\r
3:	/1b3R\r
4:	/1b4R\r
5:	/1b5R\r
6:	/1b6R\r
7:	/1b7R\r
8:	/1b8R\r

report valve pos
:	/1?6\r
    \r을 E로 치환
*/

//  \r: carriage return(CR)
//  \n: line feed(LF)

/*
Error code
01x00000: No err
01x00001: Init
01x00010: Invalid command
01x00011: Invalid operand
01x00100: Missing trailer [R]
01x00111: Device not inted
01x01000: Internal failure (valve)
01x01001: Plunger overload
01x01010: Valve overload
01x01110: A/D converter failure
01x01111: Command overflow
*/
double lipidEight[8]={ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };    //global
double toMixer[2]={0.0, 0.0};    //global
bool outbin[8]={0,0,0,0,0,0,0,0}; //초기화

int stm1stps[8]={ 0,0,0,0,0,0,0,0};
int stm2prm[2]={0,0};
int stm3prm[2]={0,0};
int lipidChecker=0;

int progr=0;
bool tirrg=1;

//bool lEimgChecker[8]={false,false,false,false,false,false,false,false};
//===========================================TX=START===========================================//
void RSsender(int baudR ) //asciiSender로 바꾼거를 신호로 출력, 문자 하나씩
{   //8N1일때 104 μs가 신호주기임   //(신호8비트[0/1], baudrate[num])
    int delayAF;
            if (baudR==9600)
            {
                delayAF = 105;
            }//귀찬으니까 하나만 설정함, 약 1/9600인 9600baud 하나임
            else
            {
                delayAF=105;
            }//기본이 9600 baud


        digitalWrite( pinRS01, LOW );     //---------------Start bit--------//
        delayMicroseconds(delayAF);
    for (int i = 0; i < 8; i++)  //8개 1세트로 무조건
    {

        if (outbin[i])
        {
            digitalWrite(pinRS01, HIGH);
        }else
        {
            digitalWrite(pinRS01, LOW);
        }

        delayMicroseconds(delayAF);
    }
        digitalWrite(pinRS01, HIGH);     //--------------Stop bit----------//
        delayMicroseconds(delayAF);

}


void asciiSender(char cmdA)   //char 한개짜리임, array불가능, binary, ascii 받아서 binary 8array로 return
{
    int delayAF = 104;

    digitalWrite(pinRS01, LOW);     //----------------START BIT----------------//
    delayMicroseconds(delayAF);

    switch (cmdA)
    {           //change to direct code, bcs array goes fail
    case '/':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;

        break;
    case '?':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case 'b':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case 'E':   //   \r임, E로 임의 변경
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case 'R':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case 'Z':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;

    case '1':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '2':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '3':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '4':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '5':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '6':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '7':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    case '8':
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);

        digitalWrite(pinRS01,HIGH);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        digitalWrite(pinRS01,LOW);
        delayMicroseconds(delayAF);
        //return outbin;
        break;
    default:
        break;
    }
    digitalWrite(pinRS01, HIGH);    //-----------------END BIT-----------------//
    //delayMicroseconds(500);

}

void rsGo(int goNuma)    //valve 회전 func, 0이면 go to home
{
        //bool signalSetp[];
        asciiSender('/');
        delay(5);
        asciiSender('1');
        delay(5);
    switch (goNuma)
    {
    case 0:
        asciiSender('Z');
        break;
    case 1:
        asciiSender('b');
        delay(5);
        asciiSender('1');
        break;
    case 2:
        asciiSender('b');
        delay(5);
        asciiSender('2');
        break;
    case 3:
        asciiSender('b');
        delay(5);
        asciiSender('3');
        break;
    case 4:
        asciiSender('b');
        delay(5);
        asciiSender('4');
        break;
    case 5:
        asciiSender('b');
        delay(5);
        asciiSender('5');
        break;
    case 6:
        asciiSender('b');
        delay(5);
        asciiSender('6');
        break;
    case 7:
        asciiSender('b');
        delay(5);
        asciiSender('7');
        break;
    case 8:
        asciiSender('b');
        delay(5);
        asciiSender('8');
        break;
    default:    //일단 home을 default로
        asciiSender('Z');
        break;
    }
    delay(5);
        asciiSender('R');
        delay(5);
        asciiSender('E');
        delay(5);
}
/*
void reportPos() //report valve pos
{    // /1?6\r
        RSsender(asciiSender('/'),9600);
        RSsender(asciiSender('1'),9600);
        RSsender(asciiSender('?'),9600);
        RSsender(asciiSender('6'),9600);
        RSsender(asciiSender('E'),9600); //  \r
}
*/
void lipidSprinkler()
{   //lipid 순서대로 보냄
        rsGo(0);
    for (int i = 0; i < 8; i++)
    {
        if (lipidEight[i]!= 0.0)    //0이 아닐경우 작동, 어짜피 양수밖에 못들어가니깐
        {
            rsGo(i+1);    //valve i+1로 이동
            stMotor38(1,1,lipidEight[i]);   //stm1작동, lipid 이송
            delay(100);
        }
    }
}


//===========================================TX=END=============================================//

//bool inputOrigSig[];
/*
Status report code

FF  busy
80  command가 병신
90  not home, 지금 home이 아님
E0  block, 밸브가 안돌아감
E1  sensor error, valve position sensor 문제
E2  missing main ref, 밸브 ref missing
E3  missing ref, valve 몇포트짜리인지 몰?루 상태
E4  bad ref polarity, 밸브의 마그넷 어딧는지 모르는상태

이중, FF, 80, 90, + E0,E1,E2 정도 파악하면 될듯

*/
//===========================================RX=START===========================================//
//일단 rs232로도 데이터 수신 가능하게 코드는 짜둠

int binaryChecker(int uraa, bool chekkk, bool rightNum)  //맞으면 bool 1 return
{   //return chekkk==rightNum; 과 동일하나 편의상 늘림
    if (chekkk==rightNum)   //맞으면 iii를 그냥 돌려줌, 틀리면 iii를 0으로 보냄
    {
        return uraa;
    }else
    {
        return uraa=0;
    }
}

bool RSreceiver()    //rs232 data 받음, /0을 먼저 받아서 확인
{                           //  /,0,ErrorCode,Status,ETX,\r,0A 중 Error와 Status만 반환
    bool RSSig[20]={0}; //0으로 초기화
    bool rightSig[20]={0,0,0,1,0,1,1,1,1,1,0,0,0,1,1,0,0,0,0,1};//  /0
    bool Error[10]={0}; //0으로 초기화
    bool StatusR[10]={0};   //0으로 초기화
    bool ETXSig[30]={0};    //0으로 초기화
    bool EXrightSig[30]={0,0,0,0,0,0,1,1, 0,0,0,0,1,1,0,1, 0,0,0,0,1,0,1,0};//  03,\r,0A
    int moow=0;
        for (int iii = 0; iii < 20; iii++)
        {
        RSSig[iii]=digitalRead(pinRS02);
        iii = binaryChecker(iii, RSSig[iii], rightSig[iii]);
        delayMicroseconds(105);
        }
        if (RSSig==rightSig)    //복잡하지만 편의상 넣음 if 빼고 안에있는거 밖으로 빼도 똑같이 돌아감
        {
            for (int i = 0; i < 10; i++)    //첫 10비트, error code
            {
                Error[i]=digitalRead(pinRS02);
                delayMicroseconds(105);
            }
            for (int ii = 0; ii < 10; ii++) //다음 10비트, status report
            {
                StatusR[ii]=digitalRead(pinRS02);
                delayMicroseconds(105);
            }
            for (int iiii = 0; iiii < 30; iiii++)  //03,\r,0A 순으로 30비트 , 원래는 체크 필요
            {
                ETXSig[iiii]=digitalRead(pinRS02);
                iiii = binaryChecker(iiii, ETXSig[iiii], EXrightSig[iiii]);
                delayMicroseconds(105);
            }
        }
}

//===========================================RX=END=============================================//

//========================================TTL.ver=START==========================================//

QSerialPort sserial; //set as obj

void serialInit()
{
    qDebug() << "开始串口初始化...";

    if (sserial.isOpen()) {
        qDebug() << "关闭现有串口连接";
        sserial.close();
        delay(500);
    }

    delay(100);

    sserial.setPortName("/dev/ttyUSB0");
    sserial.setBaudRate(QSerialPort::Baud9600);
    sserial.setParity(QSerialPort::NoParity);
    sserial.setStopBits(QSerialPort::OneStop);
    sserial.setDataBits(QSerialPort::Data8);
    sserial.setFlowControl(QSerialPort::NoFlowControl);

    if (!sserial.open(QIODevice::ReadWrite)) {
        qCritical() << "串口打开失败:" << sserial.errorString();
        return;
    }

    sserial.clear(QSerialPort::AllDirections);
    delay(300);

    qDebug() << "串口初始化成功";
}

void rsGoTTL(int goNumb)
{
    if (!sserial.isOpen()) {
        qDebug() << "串口未打开，重新初始化";
        serialInit();
        if (!sserial.isOpen()) {
            qDebug() << "串口初始化失败！";
            return;
        }
    }

    sserial.clear(QSerialPort::AllDirections);
    delay(100);

    QString command;
    int waitTime;

    switch (goNumb)
    {
    case 0:
        command = "/1ZR\r";
        waitTime = 5000;  // 复位5秒，必须充足
        qDebug() << "发送复位命令 - 确保到Home位置";
        break;
    case 1:
        command = "/1b1R\r";
        waitTime = 3500;  // 位置切换3.5秒
        qDebug() << "转到位置: 1";
        break;
    case 2:
        command = "/1b2R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 2";
        break;
    case 3:
        command = "/1b3R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 3";
        break;
    case 4:
        command = "/1b4R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 4";
        break;
    case 5:
        command = "/1b5R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 5";
        break;
    case 6:
        command = "/1b6R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 6";
        break;
    case 7:
        command = "/1b7R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 7";
        break;
    case 8:
        command = "/1b8R\r";
        waitTime = 3500;
        qDebug() << "转到位置: 8";
        break;
    default:
        qDebug() << "无效位置:" << goNumb;
        return;
    }

    // 发送命令
    qint64 bytesWritten = sserial.write(command.toUtf8());
    if (bytesWritten == -1) {
        qDebug() << "命令发送失败:" << sserial.errorString();
        return;
    }

    sserial.flush();
    qDebug() << "命令已发送，等待" << waitTime << "ms";
    delay(waitTime);

    // 对于复位，再额外确认一下
    if(goNumb == 0) {
        qDebug() << "复位完成，额外等待1秒确保稳定";
        delay(1000);
    }

    qDebug() << "位置转换完成";
}

void reportPosTTL() //report valve pos, Qserial 사용
{    // /1?6\r
        sserial.write("/1?6\r");
        sserial.flush();
        delay(10);
}





//========================================TTL.ver=END===========================================//
//==========================================GUI=START===========================================//
MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
{
    ui->setupUi(this);

    ui->tabWidget->setTabEnabled(1,false);
    initUI();
    //qthr = new threadRunner(this);
    //connect(qthr,SIGNAL())
    //getPrg(totalP);
}

MainWindow::~MainWindow()
{
    //stopMotor();

    delete ui;
}


void lipidSprinklerTTL()
{
    qDebug() << "=== 开始液体分配序列 ===";

    // 只在开始复位一次
    qDebug() << "复位分流器到Home位置...";
    rsGoTTL(0);

    for (int i = 0; i < 8; i++)
    {
        if (stm1stps[i] != 0)
        {
            qDebug() << "--- 处理位置" << (i+1) << " ---";
            qDebug() << "需要步数:" << stm1stps[i];

            // 直接转到目标位置，不再复位
            qDebug() << "转到位置" << (i+1);
            rsGoTTL(i+1);

            // 运行电机
            qDebug() << "开始电机运行...";
            stMotor40(1,1,stm1stps[i]);
            qDebug() << "电机运行完成";

            lipidChecker=i+1;
            delay(500);  // 减少等待时间
        }
        else
        {
            qDebug() << "跳过位置" << (i+1) << "(步数为0)";
        }
    }

    // 最后回到home位置
    qDebug() << "回到Home位置";
    rsGoTTL(0);

    qDebug() << "=== 液体分配序列完成 ===";
}

void MainWindow::imgResr(int asdf) //active img_num, 1~12
{

    switch(asdf)
    {
    case 1:
        ui->img_01->setEnabled(true);
        break;
    case 2:
        ui->img_02->setEnabled(true);
        break;
    case 3:
        ui->img_03->setEnabled(true);
        break;
    case 4:
        ui->img_04->setEnabled(true);
        break;
    case 5:
        ui->img_05->setEnabled(true);
        break;
    case 6:
        ui->img_06->setEnabled(true);
        break;
    case 7:
        ui->img_07->setEnabled(true);
        break;
    case 8:
        ui->img_08->setEnabled(true);
        break;
    case 9:
        ui->img_09->setEnabled(true);
        break;
    case 10:
        ui->img_10->setEnabled(true);
        break;
    case 11:
        ui->img_11->setEnabled(true);
        break;
    case 12:
        ui->img_12->setEnabled(true);
        break;
    default :

        break;
    }

}
void MainWindow::imgKiller(int asdf) //kill img_num, 1~12
{

    switch(asdf)
    {
    case 1:
        ui->img_01->setEnabled(false);
        break;
    case 2:
        ui->img_02->setEnabled(false);
        break;
    case 3:
        ui->img_03->setEnabled(false);
        break;
    case 4:
        ui->img_04->setEnabled(false);
        break;
    case 5:
        ui->img_05->setEnabled(false);
        break;
    case 6:
        ui->img_06->setEnabled(false);
        break;
    case 7:
        ui->img_07->setEnabled(false);
        break;
    case 8:
        ui->img_08->setEnabled(false);
        break;
    case 9:
        ui->img_09->setEnabled(false);
        break;
    case 10:
        ui->img_10->setEnabled(false);
        break;
    case 11:
        ui->img_11->setEnabled(false);
        break;
    case 12:
        ui->img_12->setEnabled(false);
        break;
    default :

        break;
    }

}
void MainWindow::lineResr(int lineN)  //active line_num, 1~4
{
    switch(lineN)
    {
    case 1:
        ui->line_01->setEnabled(true);
        break;
    case 2:
        ui->line_02->setEnabled(true);
        break;
    case 3:
        ui->line_03->setEnabled(true);
        break;
    case 4:
        ui->line_04->setEnabled(true);
        break;

    }
}
void MainWindow::lineKiller(int lineN)  //kill line_num, 1~4
{
    switch(lineN)
    {
    case 1:
        ui->line_01->setEnabled(false);
        break;
    case 2:
        ui->line_02->setEnabled(false);
        break;
    case 3:
        ui->line_03->setEnabled(false);
        break;
    case 4:
        ui->line_04->setEnabled(false);
        break;

    }
}
void MainWindow::btnCheckerL()
{
    double lipidADD=lipidEight[0]+lipidEight[1]+lipidEight[2]+lipidEight[3]+lipidEight[4]+lipidEight[5]+lipidEight[6]+lipidEight[7];
    if (lipidADD==100)
    {
         if (toMixer[0]!=0&&toMixer[1]!=0)
         {
             ui->btn_01->setEnabled(true);
         }else
         {
             ui->btn_01->setEnabled(false);
         }
    }else
    {
        ui->btn_01->setEnabled(false);
    }
}
void MainWindow::on_input_num_01_valueChanged(double arg1)  //arg1은 slot 내에서만 유효
{   //lipidEight 0
   lipidEight[0]=arg1;
   btnCheckerL();

}

void MainWindow::on_input_num_02_valueChanged(double arg1)
{   //lipidEight 1
    lipidEight[1]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_03_valueChanged(double arg1)
{   //lipidEight 2
    lipidEight[2]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_04_valueChanged(double arg1)
{   //lipidEight 3
    lipidEight[3]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_05_valueChanged(double arg1)
{   //lipidEight 4
    lipidEight[4]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_06_valueChanged(double arg1)
{   //lipidEight 5
    lipidEight[5]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_07_valueChanged(double arg1)
{   //lipidEight 6
    lipidEight[6]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_08_valueChanged(double arg1)
{   //lipidEight 7
    lipidEight[7]=arg1;
    btnCheckerL();

}

void MainWindow::on_input_num_09_valueChanged(double arg1)
{   //toMixer 0
    toMixer[0]=arg1;
    btnCheckerL();
}

void MainWindow::on_input_num_10_valueChanged(double arg1)
{   //toMixer 1
    toMixer[1]=arg1;
    btnCheckerL();
}
/*
void MainWindow::on_input_num_11_valueChanged(double arg1)
{
    //auto 용, 일단 비활성, ui에 직접 간섭, lipidEight 및 toMixer에 직접 간섭
}

void MainWindow::on_input_toggle_00_valueChanged(const QString &arg1)
{
    //auto 용, 일단 비활성, ui에 직접 간섭, lipidEight 및 toMixer에 직접 간섭
}
*/
/*
void calcM()    //output: stm1stps, stm2prm, stm3prm
{// input: 생산V, 생산v, lipid%*8
 // output: stm1 - 가동step*8
 //         stm2,3 - 가동vDuty, 가동step
 //         총 running time
 //lipidEight, toMixer[0]=V, toMixer[1]=v
 //stm2prm[0]=stm2stp, stm2prm[1]=stm2delay, //stm2prm[2]=total2stp
 //stm3prm[0]=stm3stp, stm3prm[1]=stm3delay, //stm3prm[2]=total3stp

//input_prm: lipidEight[n] - lipid8 %, toMixer[0] - 생산V, toMixer[1] - 생산v
//output_prm: stm1stp(8), stm2stp, stm2delay, total2stp, stm3stp, stm3delay, total3stp
/*  //여기 계산실수있음, 버림, 이후참고용용
1cycle = 0.126 ml   //ref : max 20ml/min=max50rpm*max3.17ID*prmX    (using 1ID)
lipid8outputV=V*(lipid8%/100)*(1/4)
lipid8outputV=0.126*(lipid8stp/setstp)    //setstp=400,800,1600,3200
stm1stp(8)=lipid8stp=lipid8outputV*setstp/0.126         //정확히는 각각 +@ 필요함

stm2stp=(1/4)*V*(setstp/0.126)
stm2vel=(1/4)*v                                      // ml/min
stp/sec=(v/60)/(0.126/setstp)                //정확하지는 않음, 이후 조정 필요함
stm2delay=E6/[(v/60)/(0.126/setstp)]*(1/4)          us  //반올림값, int


stm3stp=(3/4)*V*(setstp/0.126)
stm3vel=(3/4)*v                                      // ml/min
stm3Dt=(v/60)/(0.126/setstp)*(3/4)
stm3delay=E6/[(v/60)/(0.126/setstp)]*(3/4)          us  //반올림값,round, int

total2stp=V/(0.126/setstp)*(1/4)    //내림값, floor, int    //이 수만큼 pwm 출력
total3stp=V/(0.126/setstp)*(3/4)
*/
/*
    int setstp=3200;    //딴데서 가져와도됨, 그냥 추가수정 귀찮아서 3200으로 해버림
    for (int i = 0; i < 8; i++) //일단 기본 8로, 어짜피 숫자 다 안들어오면 안움직이니까
    {
        //double aa=toMixer[0]*(setstp/0.126)*0.25*0.01*lipidEight[i];    //  =V/(0.126/setstp)*(1/4)*(1/100)*lipidEight%
        double aa=toMixer[0]*setstp*lipidEight[i]/50.4;    //  =V/(0.126/setstp)*(1/4)*(1/100)*lipidEight%
        stm1stps[i]=(int)round(aa);
    }
//    double aaa=0.25*toMixer[0]*(setstp/0.126);  //  =V*(setstp/0.126)*(1/4)
//    double bbb=0.75*toMixer[0]*(setstp/0.126);
//    double aaaa=(0.126/toMixer[1])*(60*1000000/setstp)*4;   //  =0.126*(1/v)*(60E6)/setstp*(4/1)
//    double bbbb=(0.126/toMixer[1])*(60*1000000/setstp)*(4/3);   //  =0.126*(1/v)*(60E6)/setstp*(4/3)


    double aaa=toMixer[0]*setstp*1.984127;  //  =V*(setstp/0.126)*(1/4)
    double bbb=toMixer[0]*setstp*5.952381;
    //double aaaa=(0.126/toMixer[1])*(60*1000000/setstp)*4;   //  =0.126*(1/v)*(60E6)/setstp*(4/1)
    double aaaa=30.24*1000000/(toMixer[1]*setstp);
    //double bbbb=(0.126/toMixer[1])*(60*1000000/setstp)*(4/3);   //  =0.126*(1/v)*(60E6)/setstp*(4/3)
    double bbbb=10.08*1000000/(toMixer[1]*setstp);


    stm2prm[0]=(int)round(aaa);     //stm2stp
    stm2prm[1]=(int)round(aaaa);    //stm2delay
    stm3prm[0]=(int)round(bbb);     //stm2stp
    stm3prm[1]=(int)round(bbbb);    //stm2delay
}
*/
void calcM()    //output: stm1stps, stm2prm, stm3prm
{

    /*
    보정값
      ,mm3(ul)
    1: 746.56
    2: 746.56
    3: 746.56
    4: 825.1
    5: 825.1
    6: 825.1

    lp->mc:431.89
    aq->mc:431.89
    mc->out: 235.62

    전체 속도는 2.5베

    */
    // input: 생산V, 생산v, lipid%*8
 // output: stm1 - 가동step*8
 //         stm2,3 - 가동vDuty, 가동step
 //         총 running time
 //lipidEight, toMixer[0]=V, toMixer[1]=v
 //stm2prm[0]=stm2stp, stm2prm[1]=stm2delay, //stm2prm[2]=total2stp
 //stm3prm[0]=stm3stp, stm3prm[1]=stm3delay, //stm3prm[2]=total3stp

//input_prm: lipidEight[n] - lipid8 %, toMixer[0] - 생산V, toMixer[1] - 생산v
//output_prm: stm1stp(8), stm2stp, stm2delay, total2stp, stm3stp, stm3delay, total3stp
/*  //여기 계산실수있음, 버림, 이후참고용용
1cycle = 0.126 ml   //ref : max 20ml/min=max50rpm*max3.17ID*prmX    (using 1ID)
lipid8outputV=V*(lipid8%/100)*(1/4)
lipid8outputV=0.126*(lipid8stp/setstp)    //setstp=400,800,1600,3200
stm1stp(8)=lipid8stp=lipid8outputV*setstp/0.126         //정확히는 각각 +@ 필요함

stm2stp=(1/4)*V*(setstp/0.126)
stm2vel=(1/4)*v                                      // ml/min
stp/sec=(v/60)/(0.126/setstp)                //정확하지는 않음, 이후 조정 필요함
stm2delay=E6/[(v/60)/(0.126/setstp)]*(1/4)          us  //반올림값, int


stm3stp=(3/4)*V*(setstp/0.126)
stm3vel=(3/4)*v                                      // ml/min
stm3Dt=(v/60)/(0.126/setstp)*(3/4)
stm3delay=E6/[(v/60)/(0.126/setstp)]*(3/4)          us  //반올림값,round, int

total2stp=V/(0.126/setstp)*(1/4)    //내림값, floor, int    //이 수만큼 pwm 출력
total3stp=V/(0.126/setstp)*(3/4)
*/
//fix: 1cycle=0.315ml, 1step=0.315/3200 ml

    int setstp=3200;

        // 清零数组，确保干净状态
        for(int i = 0; i < 8; i++) {
            stm1stps[i] = 0;
        }

        for (int i = 0; i < 8; i++)
        {
            // 只处理有输入值的位置
            if(lipidEight[i] > 0.0) {
                double aa = toMixer[0]*setstp*lipidEight[i]/50.4;

                switch (i)
                {
                case 0: case 1: case 2:
                    aa = aa + 7584.101587;
                    stm1stps[i] = (int)round(aa);
                    break;
                case 3: case 4: case 5:
                    aa = aa + 8381.968254;
                    stm1stps[i] = (int)round(aa);
                    break;
                case 6: case 7:
                    aa = aa + 8381.968254;
                    stm1stps[i] = (int)round(aa);
                    break;
                }
                qDebug() << "位置" << (i+1) << "输入:" << lipidEight[i] << "% 计算步数:" << stm1stps[i];
            }
        }

        // 计算stm2和stm3参数
        double aaa=toMixer[0]*setstp*4.9603175+4387.453968;
        double bbb=toMixer[0]*setstp*14.8809525+4387.453968;
        double aaaa=(30.24*1000000)/(toMixer[1]*setstp);
        double bbbb=(10.08*1000000)/(toMixer[1]*setstp);

        stm2prm[0]=(int)round(aaa);
        stm2prm[1]=(int)round(aaaa);
        stm3prm[0]=(int)round(bbb);
        stm3prm[1]=(int)round(bbbb);
    }
void MainWindow::on_btn_01_clicked()
{
    qDebug() << "=== 开始新的运行周期 ===";

    // 1. 先计算参数，检查结果
    calcM();

    // 2. 重要！检查计算结果
    qDebug() << "=== 输入值检查 ===";
    for(int i = 0; i < 8; i++) {
        qDebug() << "lipidEight[" << i << "] = " << lipidEight[i];
    }
    qDebug() << "toMixer[0] = " << toMixer[0];
    qDebug() << "toMixer[1] = " << toMixer[1];

    qDebug() << "=== 计算的步数 ===";
    int validPositions = 0;
    for(int i = 0; i < 8; i++) {
        qDebug() << "stm1stps[" << i << "] = " << stm1stps[i];
        if(stm1stps[i] != 0) {
            validPositions++;
        }
    }
    qDebug() << "总共有效位置数:" << validPositions;

    if(validPositions == 0) {
        qDebug() << "错误：没有计算出任何有效步数！";
        return;
    }

    // 3. 重新初始化串口
    serialInit();
    delay(500);

    // 4. 页面切换
    ui->tabWidget->setCurrentIndex(1);
    ui->tabWidget->setTabEnabled(0,false);
    ui->tabWidget->setTabEnabled(1,true);
    delay(10);

    QApplication::processEvents();

    // 5. 开始液体分配
    lipidSprinklerTTL();

    delay(1000);

    // 6. 启动其他电机
    stmT2 = new stmCtr(2,1,stm2prm[1],stm2prm[0],nullptr);
    stmT3 = new stmCtr(3,1,stm3prm[1],stm3prm[0],nullptr);
    connect(stmT2, &stmCtr::progressUpdater,ui->progressBar_01,&QProgressBar::setValue,Qt::QueuedConnection);
    stmT2->start();
    stmT3->start();
}

void MainWindow::on_btn_02_clicked()
{
//reset all
//
    emgStopM(); //not working now
    //threadA->quit();
    initUI();
    /*
    stmT2->quit();  //cut stm, working but aborted
    stmT3->quit();  //loop makes err
    stmT2->wait();
    stmT3->wait();
    stmT2->setParent(nullptr);
    stmT3->setParent(nullptr);
    delete stmT2;
    delete stmT3;
    */
    //stmT2=nullptr;
    //stmT2=nullptr;
    QApplication::processEvents();  //force update UI

    ui->tabWidget->setCurrentIndex(0);
    ui->tabWidget->setTabEnabled(0,true);
    ui->tabWidget->setTabEnabled(1,false);

    //reset all to init cond

}

void MainWindow::on_btn_03_clicked()
{
    ui->btn_03->setVisible(false);
}

void MainWindow::initUI()   //init all
{
    ui->btn_01->setEnabled(false);
    ui->progressBar_01->setValue(0);
    ui->img_01->setEnabled(false);
    ui->img_02->setEnabled(false);
    ui->img_03->setEnabled(false);
    ui->img_04->setEnabled(false);
    ui->img_05->setEnabled(false);
    ui->img_06->setEnabled(false);
    ui->img_07->setEnabled(false);
    ui->img_08->setEnabled(false);
    ui->img_09->setEnabled(false);
    ui->img_10->setEnabled(false);
    ui->img_11->setEnabled(false);
    ui->img_12->setEnabled(false);
    ui->line_01->setEnabled(false);
    ui->line_02->setEnabled(false);
    ui->line_03->setEnabled(false);
    ui->line_04->setEnabled(false);
    ui->input_num_01->setValue(0);
    ui->input_num_02->setValue(0);
    ui->input_num_03->setValue(0);
    ui->input_num_04->setValue(0);
    ui->input_num_05->setValue(0);
    ui->input_num_06->setValue(0);
    ui->input_num_07->setValue(0);
    ui->input_num_08->setValue(0);
    ui->input_num_09->setValue(0);
    ui->input_num_10->setValue(0);
    ui->btn_03->setVisible(false);   //expt

    for (int asda=0;asda<8;asda++)
    {
        lipidEight[asda]=0;
    }
    for (int qwer=0;qwer<8;qwer++)
    {
        toMixer[qwer]=0;
    }

    //ui->text_00->setText("K");        //use it if err on UI
    //ui->text_01->setText("DC-cholesterol");
}
//============================================GUI=END===========================================//

void MainWindow::on_progressBar_01_valueChanged(int value)
{
    if (value==100){
        ui->btn_03->setVisible(true);
    }
}
/*
void MainWindow::stopMotor()
{
    if (stmT2)
    {
        stmT2->stopThread();
        stmT2->wait();
        stmT2->stopMotor();
        delete stmT2;
        stmT2 = nullptr;
    }
    if (stmT3)
    {
        stmT3->stopThread();
        stmT3->wait();
        stmT3->stopMotor();
        delete stmT3;
        stmT3 = nullptr;

    }
}
*/
