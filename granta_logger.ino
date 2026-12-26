/* КРУИЗ ГРАНТА v2.2 ТЕСТ */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#define FW_VERSION     "2.2-cruiz-f11-test"
#include <Update.h>
#include <FS.h>
#include <LittleFS.h>
#include <driver/twai.h>
#define AP_SSID        "CanGR"
#define AP_PASS        "granta2026"
#define CAN_TX_PIN     GPIO_NUM_16
#define CAN_RX_PIN     GPIO_NUM_17
#define LOG_PATH       "/log.txt"
#define LOG_MAX_BYTES  (1400UL * 1024UL)
#define RAM_LOG_LINES  150
#define FLUSH_INTERVAL 1000
#define FLUSH_SIZE     1500
WebServer server(80);
struct St { int speed=0; uint8_t lampCc=0; bool canSeen=false, ccBlink=false, recording=false, modeFull=true; uint8_t fsm=0; String lastErr=""; uint32_t txOk=0,txErr=0,p35d=0; }; st;
uint32_t txPauseUntil=0, last35dMs=0;
uint32_t rxGarbageTotal=0,rxGarbageRun=0,rxValidTotal=0,rxRestartCount=0; bool busOffWas=false;
#define FSMQ_LEN 8
uint32_t fsmQ[FSMQ_LEN]; int fsmQHead=0,fsmQTail=0;
bool fsmQPush(uint32_t v){int n=(fsmQHead+1)%FSMQ_LEN;if(n==fsmQTail)return false;fsmQ[fsmQHead]=v;fsmQHead=n;return true;}
bool fsmQPop(uint32_t &v){if(fsmQHead==fsmQTail)return false;v=fsmQ[fsmQTail];fsmQTail=(fsmQTail+1)%FSMQ_LEN;return true;}
#define RXQ_LEN 32
struct RxRec{uint32_t id;uint8_t len;uint8_t data[8];};
RxRec rxQ[RXQ_LEN];int rxQHead=0,rxQTail=0;
bool rxQPush(uint32_t id,uint8_t len,const uint8_t*d){int n=(rxQHead+1)%RXQ_LEN;if(n==rxQTail)return false;rxQ[rxQHead].id=id;rxQ[rxQHead].len=len;memcpy(rxQ[rxQHead].data,d,len>8?8:len);rxQHead=n;return true;}
bool rxQPop(uint32_t &id,uint8_t &len,uint8_t*data){if(rxQHead==rxQTail)return false;id=rxQ[rxQTail].id;len=rxQ[rxQTail].len;memcpy(data,rxQ[rxQTail].data,8);rxQTail=(rxQTail+1)%RXQ_LEN;return true;}
String ramLog[RAM_LOG_LINES];int ramHead=0,ramCount=0;String flushBuf="";uint32_t lastFlush=0,recBytes=0;File logFile;
void ramLogPush(const String& l){ramLog[ramHead]=l;ramHead=(ramHead+1)%RAM_LOG_LINES;if(ramCount<RAM_LOG_LINES)ramCount++;}
void flushLog(){if(flushBuf.length()==0)return;if(logFile){logFile.print(flushBuf);logFile.flush();}recBytes+=flushBuf.length();flushBuf="";lastFlush=millis();}
void logStartRecording(){if(!LittleFS.exists(LOG_PATH))LittleFS.open(LOG_PATH,"w").close();logFile=LittleFS.open(LOG_PATH,"a");recBytes=0;flushBuf="";st.recording=(bool)logFile;if(!st.recording)st.lastErr="Нет файла";}
void logStopRecording(){flushLog();if(logFile)logFile.close();st.recording=false;}
void fileLogAppend(const String& l){if(!st.recording)return;flushBuf+=l;
flushBuf+=\n;if(flushBuf.length()>=FLUSH_SIZE||millis()-lastFlush>=FLUSH_INTERVAL)flushLog();if(recBytes>LOG_MAX_BYTES){logStopRecording();st.lastErr="Переполнение";}}
void logFrame(const char*t,uint32_t id,const uint8_t*d,uint8_t len){char line[100];int pos=snprintf(line,sizeof(line),"%lu [%s] %03X:",(unsigned long)millis(),t,(unsigned)id);for(uint8_t i=0;i<len&&pos<(int)sizeof(line)-4;i++)pos+=snprintf(line+pos,sizeof(line)-pos," %02X",d[i]);ramLogPush(String(line));fileLogAppend(String(line));}
void logMsg(const String& m){char line[100];snprintf(line,sizeof(line),"%lu === %s ===",(unsigned long)millis(),m.c_str());ramLogPush(String(line));fileLogAppend(String(line));}

static inline uint32_t mmc_millis(){return millis();}
bool mmc_tx(uint32_t id,const uint8_t*d,uint8_t len);
bool mmc_rx(uint32_t*id,uint8_t*len,uint8_t*data);
void mmc_post_event(uint32_t arg);
static const uint8_t MMC_TPL_CRUISE[8]={0};
typedef struct{uint8_t abc,ad8,ada;}mmc_g;static mmc_g G={0,0,0};static uint8_t mmc_fsm_state=0,mmc_cnt=0;static uint32_t mmc_sched_last_token=0;static uint8_t rxLastP1=0xFF,rxLastP2=0xFF;
#define MMC_TOKEN_MS 100
#define MMC_CAN_ID_CRUISE 0x4A2
static uint8_t mmc_h(uint8_t x){uint8_t v=0;if(x&0x80)v^=0xC9;if(x&0x40)v^=0xEA;if(x&0x20)v^=0x75;if(x&0x10)v^=0xB4;if(x&0x02)v^=0x98;if(x&0x01)v^=0x4C;return v;}
static uint8_t mmc_c_const(uint8_t ad8){uint8_t c=0xF1;if(ad8&(0x40|0x80))c=0xB1;if(ad8&0x08)c|=0x08;return c;}
static void mmc_handler_set(){G.abc=1;switch(mmc_fsm_state){case 0:mmc_fsm_state=1;break;case 1:if((G.ada&3)==0)mmc_fsm_state=2;else G.ad8^=0x08;break;case 2:if((G.ada&3)==0)mmc_fsm_state=0;else G.ad8^=0x08;break;default:mmc_fsm_state=0;}}
static void mmc_handler_up(){if(mmc_fsm_state==0)return;G.ad8^=0x80;}
static void mmc_handler_down(){if(mmc_fsm_state==0)return;if(mmc_fsm_state==1&&(G.ada&3)==0)G.ad8^=0x08;else G.ad8^=0x40;}
static void mmc_fsm_run(uint32_t arg){switch(arg){case 1:mmc_handler_set();break;case 3:mmc_handler_up();break;case 4:mmc_handler_down();break;case 5:mmc_fsm_state=0;G.ad8=0;G.abc=0;}}
static void mmc_scheduler_step(){uint32_t now=mmc_millis();if(now-mmc_sched_last_token>=MMC_TOKEN_MS){mmc_sched_last_token=now;if(G.abc!=0){uint8_t f[8]={0};uint8_t p1=(uint8_t)((mmc_fsm_state<<4)|(mmc_cnt&0x0F));f[0]=G.ad8;f[1]=p1;f[2]=mmc_c_const(G.ad8)^mmc_h(p1);mmc_tx(MMC_CAN_ID_CRUISE,f,8);mmc_cnt=(mmc_cnt+1)&0x0F;G.ad8=0;if(mmc_fsm_state!=0&&(G.ada&0xC0)==0)G.abc=0;}}}
static void mmc_rx_dispatch(){uint32_t id;uint8_t len;uint8_t d[8];if(!mmc_rx(&id,&len,d))return;if(len<1)return;if(id==0x035D&&len>=5){if(d[4]!=G.ada){G.ada=d[4];mmc_post_event(0x035D);}}else if(id==0x4A2&&len>=3){uint8_t p1=d[1],p2=d[2]&0x0F;if(p1!=rxLastP1||p2!=rxLastP2){rxLastP1=p1;rxLastP2=p2;if(G.abc)G.abc=0;}}}
static void mmc_core_init(){mmc_fsm_state=0;G.ad8=0;G.ada=0;G.abc=0;mmc_cnt=0;mmc_sched_last_token=0;}
static void mmc_core_tick(){mmc_rx_dispatch();mmc_scheduler_step();}

static const uint32_t ID_LAMPS=0x35D,ID_SPEED=0x1F9,ID_DIAG_RESP=0x7E8;
uint8_t udsResp[8]={0},udsRespLen=0;uint32_t udsRespCount=0;

bool canSend(uint32_t id,const uint8_t*d,uint8_t len){if(!len)return false;twai_message_t m={};m.identifier=id;m.extd=0;m.data_length_code=len;memcpy(m.data,d,len);if(twai_transmit(&m,pdMS_TO_TICKS(20))==ESP_OK){st.txOk++;logFrame("TX",id,d,len);return true;}st.txErr++;st.lastErr="CAN err";return false;}
String hex8(uint8_t b){char buf[3];sprintf(buf,"%02X",b);return String(buf);}

static const uint32_t MMC_CAN_ID_DIAG=0x7E0;
bool diagRstStream=false;uint32_t diagRstLast=0;bool diagSessionSent=false;
static void diagSend(const uint8_t*u,uint8_t n,const char*tag){uint8_t f[8]={0xAA};f[0]=n;memcpy(&f[1],u,n);canSend(MMC_CAN_ID_DIAG,f,8);char l[80];snprintf(l,sizeof(l),"[UDS] %s ",tag);for(int i=0;i<n;i++)snprintf(l+strlen(l),sizeof(l)-strlen(l),"%02X ",u[i]);logMsg(String(l));}
static void diagSessionOn(){if(diagSessionSent)return;const uint8_t u[2]={0x10,0x01};diagSend(u,2,"10 01");diagSessionSent=true;}
static void diagRcrOn(){const uint8_t u[5]={0x2F,0x00,0x0A,0x06,0xFF};diagSend(u,5,"2F 000A 06FF");}
static void diagRcrOff(){const uint8_t u[5]={0x2F,0x00,0x0A,0x00,0x00};diagSend(u,5,"2F 000A 0000");}
static void diagTick(){if(!diagRstStream||G.abc)return;if(millis()-diagRstLast<500)return;diagRstLast=millis();const uint8_t u[2]={0x11,0x01};diagSend(u,2,"11 01");}

bool mmc_tx(uint32_t id,const uint8_t*d,uint8_t len){if(!len)return false;if((int32_t)(millis()-txPauseUntil)<0){ramLogPush(String(millis())+" [ПАУЗА] "+hex8(id)+" отброшен");return false;}return canSend(id,d,len);}
bool mmc_rx(uint32_t*id,uint8_t*len,uint8_t*data){return rxQPop(*id,*len,data);}
void mmc_post_event(uint32_t arg){char l[80];snprintf(l,sizeof(l),"%lu [FSM] arg=%lu fsm=%u ad8=%02X abc=%u",(unsigned long)millis(),(unsigned long)arg,(unsigned)mmc_fsm_state,(unsigned)(G.ad8&0xFF),(unsigned)G.abc);ramLogPush(String(l));fileLogAppend(String(l));}

void lampUpdate(const uint8_t*d){uint8_t b=d[4];st.canSeen=true;st.lampCc=(b&0x01)?3:((b&0x40)?1:0);st.ccBlink=(b&0x02)!=0;static uint8_t pl=0xFF;if(b!=pl){pl=b;logMsg(String("КП: 35D b4=0x")+hex8(b));}}
void rxProcess(const twai_message_t& rx){if(rx.data_length_code==0||rx.data_length_code>8||rx.identifier<0x100||rx.identifier>0x7FF){rxGarbageTotal++;if(++rxGarbageRun>=30)twaiRestore("мусор");return;}rxGarbageRun=0;rxValidTotal++;if(rx.identifier==ID_LAMPS||rx.identifier==0x4A2)logFrame("RX",rx.identifier,rx.data,rx.data_length_code);else if(st.recording&&st.modeFull)logFrame("RX",rx.identifier,rx.data,rx.data_length_code);if(rx.identifier==ID_LAMPS&&rx.data_length_code>=5){uint32_t n=millis();if(last35dMs){uint32_t dt=n-last35dMs;if(dt<2000)st.p35d=st.p35d?(st.p35d*7+dt)/8:dt;}last35dMs=n;lampUpdate(rx.data);}else if(rx.identifier==ID_SPEED&&rx.data_length_code>=4){st.speed=((rx.data[2]<<8)|rx.data[3])/100;}if(rx.identifier==ID_DIAG_RESP&&rx.data_length_code>=1){udsRespLen=rx.data_length_code;memcpy(udsResp,rx.data,udsRespLen);udsRespCount++;logFrame("UDS",rx.identifier,rx.data,rx.data_length_code);}rxQPush(rx.identifier,rx.data_length_code,rx.data);}
void canTask(){twai_message_t r;while(twai_receive(&r,0)==ESP_OK)rxProcess(r);}
void twaiRestore(const char*reason){twai_stop();if(twai_start()==ESP_OK){rxRestartCount++;logMsg(String("[RX] rev: ")+reason+" #"+rxRestartCount);}else st.lastErr="TWAI rev fail";rxGarbageRun=0;}
String twaiStateName(uint32_t s){switch(s){case TWAI_STATE_STOPPED:return "STOPPED";case TWAI_STATE_RUNNING:return "RUNNING";case TWAI_STATE_BUS_OFF:return "BUS_OFF";case TWAI_STATE_RECOVERING:return "RECOVERING";default:return "BUSY";}}
void canBusOffCheck(){twai_status_info_t s;if(twai_get_status_info(&s)!=ESP_OK)return;if(s.state==TWAI_STATE_BUS_OFF){if(!busOffWas){busOffWas=true;twai_initiate_recovery();logMsg("[RX] BUS-OFF: recovery");}}else if(busOffWas&&s.state==TWAI_STATE_STOPPED){busOffWas=false;if(twai_start()==ESP_OK){rxRestartCount++;logMsg(String("[RX] BUS-OFF: ok #")+rxRestartCount);}else st.lastErr="TWAI start fail";}}

enum {TST_IDLE=0,TST_T1,TST_T2,TST_T3,TST_T4,TST_T5,TST_T6,TST_T7,TST_T8};
static const char* TST_NAMES[]={"-","T1","T2","T3","T4","T5","T6","T7","T8"};
static const uint8_t T6_V[]={0x00,0x01,0x02,0x04,0x08,0x40,0x80,0x61,0x62,0x64,0x68};
static const uint16_t T7_P[]={50,100,200,500};
struct TestCtl{int stage=0,step=0,idx=0;uint32_t tNext=0,tMark=0;String stat="--"};static TestCtl tst;
static void buildSpecFrame(uint8_t a,uint8_t p,uint8_t*f){for(int i=0;i<8;i++)f[i]=0;f[0]=a;f[1]=p;f[2]=mmc_c_const(a)^mmc_h(p);}
static void testLog(const String& s){logMsg(String("[")+(tst.stage?TST_NAMES[tst.stage]:"TEST")+"] "+s);}
static bool twaiReinstallMode(twai_mode_t m){twai_driver_uninstall();twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN,CAN_RX_PIN,m);twai_timing_config_t t=TWAI_TIMING_CONFIG_500KBITS();twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();return twai_driver_install(&g,&t,&f)==ESP_OK&&twai_start()==ESP_OK;}
void testStart(){if(tst.stage)testStop();tst=TestCtl();tst.stage=TST_T1;tst.tNext=millis()+3000;testLog("старт T1");}
void testStop(){if(!tst.stage)return;if(tst.stage==TST_T2)twaiReinstallMode(TWAI_MODE_NORMAL);tst.stage=0;tst.stat="stop";testLog("стоп");}

void testTick(){if(tst.stage==0)return;if((int32_t)(millis()-tst.tNext)<0)return;uint8_t f[8];
  case TST_T1: { twai_status_info_t s; if(twai_get_status_info(&s)==ESP_OK){String m="состояние="+twaiStateName(s.state)+" txErr="+String(s.tx_error_counter)+" rxErr="+String(s.rx_error_counter)+" txLost="+String(s.tx_failed_count)+" arbLost="+String(s.arb_lost_count)+" txOk="+String(st.txOk)+" txFail="+String(st.txErr);testLog(m);}else testLog("нет статуса TWAI"); tst.stage=TST_T2;tst.step=0;tst.tNext=millis()+150; break;}
  case TST_T2: { if(tst.step==0){tst.step=1;tst.tMark=rxValidTotal;if(!twaiReinstallMode(TWAI_MODE_NO_ACK)){testLog("T2 FAIL");twaiReinstallMode(TWAI_MODE_NORMAL);tst.stage=0;tst.stat="T2 FAIL";break;}buildSpecFrame(0,0x01,f);twai_message_t m={};m.identifier=MMC_CAN_ID_CRUISE;m.data_length_code=8;memcpy(m.data,f,8);m.flags=TWAI_MSG_FLAG_SELF;if(twai_transmit(&m,pdMS_TO_TICKS(50))!=ESP_OK){testLog("T2 FAIL");twaiReinstallMode(TWAI_MODE_NORMAL);tst.stage=0;tst.stat="T2 FAIL";break;}testLog("жду эхо");tst.tNext=millis()+200;}else{bool g=rxValidTotal-tst.tMark>0;testLog(g?"T2 PASS":"T2 FAIL");tst.stat=g?"T2 PASS":"T2 FAIL";twaiReinstallMode(TWAI_MODE_NORMAL);tst.stage=TST_T3;tst.step=0;tst.tNext=millis()+150;} break;}
  case TST_T3: { buildSpecFrame(0,0x02,f);bool ok=canSend(MMC_CAN_ID_CRUISE,f,8);if(tst.step==0){tst.step=1;tst.tNext=millis()+100;if(!ok){testLog("T3 FAIL");tst.stage=0;tst.stat="T3 FAIL";}}else{testLog(ok?"T3 PASS":"T3 FAIL");tst.stat=ok?"T3 PASS":"T3 FAIL";tst.stage=TST_T4;tst.step=0;tst.tNext=millis()+300;}} break;}
  case TST_T4: { if(tst.step==0){tst.step=1;buildSpecFrame(0,0x03,f);canSend(MMC_CAN_ID_CRUISE,f,8);testLog("T4: смотри лампы");tst.tNext=millis()+7000;tst.stat="T4";}else{testLog("T4 готов");tst.stage=TST_T5;tst.step=0;tst.idx=0;tst.tNext=millis()+200;} break;}
  case TST_T5: { if(tst.idx<30){buildSpecFrame(0,tst.idx,f);canSend(MMC_CAN_ID_CRUISE,f,8);tst.idx++;tst.tNext=millis()+100;}else{testLog("T5 готов");tst.stat="T5 PASS";tst.stage=TST_T6;tst.step=0;tst.idx=0;tst.tNext=millis()+1000;} break;}
  case TST_T6: { if(tst.idx<(int)(sizeof(T6_V)/sizeof(T6_V[0]))){uint8_t v=T6_V[tst.idx];buildSpecFrame(v,tst.idx&0x0F,f);canSend(MMC_CAN_ID_CRUISE,f,8);testLog(String("T6: 0x")+hex8(v));tst.idx++;tst.tNext=millis()+2000;}else{testLog("T6 готов");tst.stage=TST_T7;tst.step=0;tst.idx=0;tst.tNext=millis()+500;} break;}
  case TST_T7: { if(tst.step<4){if(tst.idx<15){buildSpecFrame(0,tst.idx,f);canSend(MMC_CAN_ID_CRUISE,f,8);tst.idx++;tst.tNext=millis()+T7_P[tst.step];}else{testLog(String("серия ")+T7_P[tst.step]+" мс x15");tst.step++;tst.idx=0;tst.tNext=millis()+1000;}}else{testLog("T7 готов");tst.stat="T7 PASS";tst.stage=TST_T8;tst.step=0;tst.tNext=millis()+500;} break;}
  case TST_T8: { if(tst.step==0){tst.step=1;tst.tMark=udsRespCount;const uint8_t u[2]={0x10,0x01};uint8_t f2[8];for(int i=0;i<8;i++)f2[i]=0xAA;f2[0]=2;memcpy(&f2[1],u,2);canSend(MMC_CAN_ID_DIAG,f2,8);testLog("T8: жду 7E8");tst.tNext=millis()+2000;tst.stat="T8";}else{if(udsRespCount!=tst.tMark){String r="7E8:";for(int i=0;i<udsRespLen;i++)r+=" "+hex8(udsResp[i]);if(udsResp[0]==0x50)r+=" positive";else if(udsResp[0]==0x7F)r+=String(" NRC 0x")+hex8(udsRespLen>=4?udsResp[3]:0);else r+=" weird";testLog(r);tst.stat="T8";}else{testLog("T8: нет ответа");tst.stat="T8";}tst.stage=0;testLog("конец");} break;}
}

String jsonEscape(const String& s){String o;o.reserve(s.length()+8);for(unsigned int i=0;i<s.length();i++){char c=s.charAt(i);if(c=='"')o+="\\\"";else if(c=='\\')o+="\\\\";else if(c=='\n')o+="\\n";else if(c=='\r')o+="\\r";else if(c=='/')o+="\/";else o+=c;}return o;}

const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Круиз Гранта %VER%</title><style>
body{background:#111;color:#ddd;font-family:sans-serif;margin:12px;font-size:15px}
.card{background:#1d1d1d;border-radius:10px;padding:12px;margin-bottom:12px}
h1{color:#fff;font-size:22px;margin:2px 0 4px}
h2{color:#fff;font-size:16px;margin:0 0 8px}
.pill{background:#444;border-radius:12px;padding:2px 10px;color:#fff;font-weight:bold}
.sub{color:#888;font-size:12px}
.note{color:#e8c020;font-size:12px;margin-top:8px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px}
button{background:#2a2a2a;color:#eee;border:1px solid #555;border-radius:8px;padding:12px 6px;font-size:15px;cursor:pointer;min-height:46px}
button.act{background:#2ecc71;color:#111}
button.danger{border-color:#a33;color:#faa}
.lamwrap{display:flex;flex-direction:column;align-items:center;gap:4px}
.lamp{width:64px;height:40px;border-radius:8px;border:2px solid #555;background:#222;display:flex;align-items:center;justify-content:center}
.lamp.yel{background:#e8c020;border-color:#e8c020}
.lamp.grn{background:#2ecc71;border-color:#2ecc71}
.lamp.blink{animation:bl .8s steps(2,start) infinite}
@keyframes bl{50%{opacity:.15}}
.lamlbl{font-size:11px;color:#999}
.status{display:flex;flex-wrap:wrap;gap:8px;font-size:13px}
.status span{background:#262626;border-radius:6px;padding:3px 8px}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:8px}
#log{background:#0d0d0d;border-radius:8px;padding:8px;font-family:monospace;font-size:12px;line-height:1.5;height:220px;overflow-y:auto;white-space:pre-wrap;color:lime}
.err{color:#ff5555;font-weight:bold;min-height:18px;font-size:13px;margin-top:6px}
input{background:#111;color:#eee;border:1px solid #444;border-radius:6px;padding:6px;font-size:13px}
</style></head><body>
<h1>Круиз Гранта <span class="pill">%VER%</span></h1>
<div class="card"><h2>Статус</h2><div class="status">
<span>CAN: <b id="sess">--</b></span><span>скорость: <b id="spd">0</b> км/ч</span><span>RX валидных: <b id="rxv">0</b></span>
<span>мусорных: <b id="rxg">0</b></span><span>рестартов: <b id="rxr">0</b></span><span>TX ok: <b id="txo">0</b></span><span>TX err: <b id="txe">0</b></span>
<span>35D период: <b id="p35d">--</b></span>
</div><div class="lamwrap"><div class="lamp" id="lampQ">?</div><div class="lamlbl">нет данных CAN</div></div>
<div class="lamwrap"><div class="lamp" id="lampCc">CC</div><div class="lamlbl" id="lblCc">круиз-контроль</div></div>
<div class="err" id="err"></div><div class="note">Лампы — 35D байт 4: жёлтая — включён, зелёная — активен, мигание — флаг.</div></div>
<div class="card"><h2>Кнопки</h2><div class="grid">
<button class="danger" onclick="b('OFF')">OFF</button><button onclick="b('SET')">CC · SET</button><button onclick="b('UP')">UP</button><button onclick="b('DOWN')">DOWN</button>
</div></div>
<div class="card"><h2>UDS 0x7E0</h2><div class="grid">
<button onclick="b('RCRON')">RCR вкл</button><button onclick="b('RCROFF')">RCR выкл</button><button id="btnRst" onclick="b('RST')">11 01</button>
</div><div class="note">Старт → 10 01. 11 01 пока ABC=0.</div></div>
<div class="card"><h2>Тест T1–T8</h2><div class="row"><button class="act" onclick="b('TSTART')">ЗАПУСТИТЬ</button><button class="danger" onclick="b('TSTOP')">СТОП</button></div>
<div class="status"><span>стадия: <b id="tsn">--</b></span><span>итог: <b id="tst">--</b></span></div></div>
<div class="card"><h2>Журнал</h2><div class="row"><button id="fAll" class="act" onclick="setFlt('all')">ВСЁ</button><button id="f4a2" onclick="setFlt('4a2')">4A2</button><button id="f35d" onclick="setFlt('35d')">35D</button></div>
<div class="row"><button id="mFull" onclick="rec('full')">ПОЛНЫЙ</button><button id="mCr" onclick="rec('cruise')">КРУИЗ</button></div>
<div id="log"></div><div class="status"><span>запись: <b id="recs">ВЫКЛ</b></span><span>режим: <b id="mode">ПОЛНЫЙ</b></span><span>свободно <b id="mem">?</b> из <b id="memt">?</b> КБ</span></div>
<div class="grid"><button class="act" onclick="rec('start')">СТАРТ</button><button class="danger" onclick="rec('stop')">СТОП</button><button onclick="rec('clear')">ОЧИСТИТЬ</button><button onclick="location.href='/log'">СКАЧАТЬ</button></div></div>
<div class="card"><h2>RAW TX</h2><div class="row"><input id="rawid" size="6" placeholder="4A2"><input id="rawd" size="26" placeholder="00 00 00 00 00 00 00 00"><button class="act" onclick="rawTx()">ОТПРАВИТЬ</button></div></div>
<div class="card"><h2>OTA</h2><form method="POST" action="/ota" enctype="multipart/form-data"><input type="file" name="firmware" accept=".bin"><button type="submit" class="act">ПРОШИТЬ</button></form></div>
<div class="card"><h2>DLL</h2><div class="status">
<span>fsmc: <b id="fsmc">0</b></span><span>ad8: <b id="ad8">0x00</b></span><span>p1: <b id="p1">0x00</b></span><span>cnt: <b id="cnt">0</b></span><span>ada: <b id="ada">0x00</b></span><span>abc: <b id="abc">0</b></span>
</div></div>
<script>
var flt='all',lastTail='';
function b(x){fetch('/btn?b='+x).then(r=>r.json()).then(refresh)}
function rec(x){fetch('/rec?act='+x).then(r=>r.json()).then(refresh)}
function setFlt(x){flt=x;['all','4a2','35d'].forEach(k=>{var id=k=='all'?'fAll':'f'+k;document.getElementById(id).className=(flt==k?'act':'');});applyLog();})
function applyLog(){var out='',ls=lastTail.split('\n');for(var i=0;i<ls.length;i++){var L=ls[i];if(!L)continue;var show=(flt=='all');if(!show){if(flt=='4a2')show=L.indexOf('4A2:')>=0;else if(flt=='35d')show=L.indexOf('35D:')>=0;}if(show)out+=L+'\n';}document.getElementById('log').textContent=out;document.getElementById('log').scrollTop=document.getElementById('log').scrollHeight;}
function rawTx(){var id=document.getElementById('rawid').value.trim();var d=document.getElementById('rawd').value.trim();fetch('/rawtx?id='+encodeURIComponent(id)+'&d='+encodeURIComponent(d)).then(r=>r.json()).catch(()=>{});}
function refresh(j){
document.getElementById('sess').textContent=j.can?'есть':'--';
document.getElementById('spd').textContent=j.spd;
document.getElementById('rxv').textContent=j.rxv;
document.getElementById('rxg').textContent=j.rxg;
document.getElementById('rxr').textContent=j.rxr;
var eC=document.getElementById('lampCc'),lC=document.getElementById('lblCc');
if(!j.can){eC.className='lamp';lC.textContent='нет CAN';}
else{eC.className='lamp'+(j.cc==1?' yel':j.cc==3?' grn':'')+(j.ccb?' blink':'');lC.textContent=j.cc==3?'активен':j.cc==1?'включен':'круиз';}
document.getElementById('fsmc').textContent=j.fsmc;
document.getElementById('p1').textContent=j.p1;
document.getElementById('cnt').textContent=j.cnt;
document.getElementById('ada').textContent=j.ada;
document.getElementById('ad8').textContent=j.ad8;
document.getElementById('abc').textContent=j.abc;
document.getElementById('err').textContent=j.err;
document.getElementById('recs').textContent=j.rec?'ЗАПИСЬ':'ВЫКЛ';
document.getElementById('mode').textContent=j.mode?'ПОЛНЫЙ':'КРУИЗ';
document.getElementById('mem').textContent=j.mem;
document.getElementById('memt').textContent=j.memt;
document.getElementById('btnRst').className=j.rst?'act':'';
document.getElementById('txo').textContent=j.txo;
document.getElementById('txe').textContent=j.txe;
document.getElementById('p35d').textContent=j.p35d?(j.p35d+' мс'):'--';
document.getElementById('tsn').textContent=j.tsn;
document.getElementById('tst').textContent=j.tst;
lastTail=j.tail;applyLog();}
setInterval(function(){fetch('/api').then(r=>r.json()).then(refresh).catch(()=>{})},1000);
fetch('/api').then(r=>r.json()).then(refresh);
</script>
</body></html>
)HTML;

void buildApi(String& out){
  uint32_t total=LittleFS.totalBytes()/1024,used=LittleFS.usedBytes()/1024;
  String tail="";for(int i=0;i<ramCount;i++){int idx=(ramHead-ramCount+i+RAM_LOG_LINES)%RAM_LOG_LINES;tail+=ramLog[idx]+"\n";}
  out="{";
  out+="\"fsm\":"+String(st.fsm)+",";
  out+="\"fsmc\":"+String(mmc_fsm_state)+",";
  out+="\"p1\":\""+hex8((uint8_t)((mmc_fsm_state<<4)|(mmc_cnt&0x0F)))+"\",";
  out+="\"cnt\":"+String(mmc_cnt&0x0F)+",";
  out+="\"ada\":\""+hex8(G.ada)+"\",";
  out+="\"abc\":"+String(G.abc)+",";
  out+="\"can\":"+String(st.canSeen?1:0)+",";
  out+="\"cc\":"+String(st.lampCc)+",";
  out+="\"ccb\":"+String(st.ccBlink?1:0)+",";
  out+="\"spd\":"+String(st.speed)+",";
  out+="\"ad8\":\""+hex8((uint8_t)(G.ad8&0xFF))+"\",";
  out+="\"rst\":"+String(diagRstStream?1:0)+",";
  out+="\"mem\":"+String(total-used)+",";
  out+="\"memt\":"+String(total)+",";
  out+="\"rec\":"+String(st.recording?1:0)+",";
  out+="\"mode\":"+String(st.modeFull?1:0)+",";
  out+="\"rxv\":"+String(rxValidTotal)+",";
  out+="\"rxg\":"+String(rxGarbageTotal)+",";
  out+="\"rxr\":"+String(rxRestartCount)+",";
  out+="\"txo\":"+String(st.txOk)+",";
  out+="\"txe\":"+String(st.txErr)+",";
  out+="\"p35d\":"+String(st.p35d)+",";
  out+="\"tsn\":\""+jsonEscape(tst.stage?TST_NAMES[tst.stage]:"-")+"\",";
  out+="\"tst\":\""+jsonEscape(tst.stat)+"\",";
  out+="\"err\":\""+jsonEscape(st.lastErr)+"\",";
  out+="\"tail\":\""+jsonEscape(tail)+"\"}";
}

void handleRoot(){String p=PAGE;p.replace("%VER%",FW_VERSION);server.send(200,"text/html; charset=utf-8",p);}
void handleApi(){String j;buildApi(j);server.send(200,"application/json; charset=utf-8",j);}
void handleBtn(){
  String b=server.arg("b");
  if(b=="SET"){fsmQPush(1);logMsg("[K] SET");}
  else if(b=="UP"){fsmQPush(3);logMsg("[K] UP");}
  else if(b=="DOWN"){fsmQPush(4);logMsg("[K] DOWN");}
  else if(b=="OFF"){fsmQPush(5);logMsg("[K] OFF");}
  else if(b=="RCRON")diagRcrOn();
  else if(b=="RCROFF")diagRcrOff();
  else if(b=="RST"){diagRstStream=!diagRstStream;logMsg(diagRstStream?"[UDS] 11 01 ВКЛ":"[UDS] 11 01 ВЫКЛ");}
  else if(b=="TSTART")testStart();
  else if(b=="TSTOP")testStop();
  String j;buildApi(j);server.send(200,"application/json; charset=utf-8",j);
}
void handleRec(){
  String a=server.arg("act");
  if(a=="start"){logStartRecording();logMsg(st.modeFull?"ЗАПИСЬ: ПОЛНЫЙ":"ЗАПИСЬ: КРУИЗ");}
  else if(a=="stop"){logStopRecording();logMsg("СТОП");}
  else if(a=="full")st.modeFull=true;
  else if(a=="cruise")st.modeFull=false;
  else if(a=="clear"){logStopRecording();LittleFS.remove(LOG_PATH);ramCount=0;ramHead=0;logMsg("Очищено");}
  String j;buildApi(j);server.send(200,"application/json; charset=utf-8",j);
}
void handleRawTx(){
  String idS=server.arg("id"),dS=server.arg("d");
  uint32_t id=strtoul(idS.c_str(),NULL,16);uint8_t d[8]={0};uint8_t len=0;int pos=0;
  while(len<8&&pos<(int)dS.length()){while(pos<(int)dS.length()&&dS.charAt(pos)==' ')pos++;if(pos>=(int)dS.length())break;String tok=dS.substring(pos,pos+2);d[len++]=strtoul(tok.c_str(),NULL,16);pos+=2;}
  if(id>=0x100&&id<=0x7FF&&len>0){if(canSend(id,d,len))logMsg("[RAW] "+idS);else st.lastErr="RAW err";}
  else{st.lastErr="BAD ID";logMsg("[RAW] отклонено");}
  String j;buildApi(j);server.send(200,"application/json; charset=utf-8",j);
}
void handleLogDownload(){logStopRecording();if(!LittleFS.exists(LOG_PATH)){server.send(200,"text/plain","пусто");return;}File f=LittleFS.open(LOG_PATH,"r");server.sendHeader("Content-Disposition","attachment; filename=\"mmc_log.txt\"");server.streamFile(f,"application/octet-stream");f.close();}
void handleOtaGet(){server.send(200,"text/html; charset=utf-8","<!DOCTYPE html><html><head><meta charset='utf-8'><title>OTA</title></head><body style='background:#111;color:#ddd'><h2>OTA</h2><form method='POST' action='/ota' enctype='multipart/form-data'><input type='file' name='firmware' accept='.bin'><br><br><button type='submit' style='padding:12px 24px'>ПРОШИТЬ</button></form><p><a href='/' style='color:#6cf'>назад</a></p></body></html>");}
void handleOtaUpload(){HTTPUpload&up=server.upload();if(up.status==UPLOAD_FILE_START){st.lastErr="OTA: приём";logStopRecording();if(!Update.begin(UPDATE_SIZE_UNKNOWN))st.lastErr="OTA: start fail";}else if(up.status==UPLOAD_FILE_WRITE){if(Update.write(up.buf,up.currentSize)!=up.currentSize)st.lastErr="OTA: write fail";}else if(up.status==UPLOAD_FILE_END){if(Update.end(true)){LittleFS.end();delay(300);ESP.restart();}else st.lastErr="OTA: "+String(Update.getError());}}

void setupWeb(){server.on("/",HTTP_GET,handleRoot);server.on("/api",HTTP_GET,handleApi);server.on("/btn",HTTP_GET,handleBtn);server.on("/rec",HTTP_GET,handleRec);server.on("/rawtx",HTTP_GET,handleRawTx);server.on("/log",HTTP_GET,handleLogDownload);server.on("/ota",HTTP_GET,handleOtaGet);server.on("/ota",HTTP_POST,[](){server.send(200,"text/html","<p>Перезагрузка...</p>");},handleOtaUpload);server.begin();}

void setup(){
  Serial.begin(115200);
  if(!LittleFS.begin(true))Serial.println("LF err");
  WiFi.mode(WIFI_AP);WiFi.softAP(AP_SSID,AP_PASS);Serial.print("AP: ");Serial.println(AP_SSID);Serial.print("IP: ");Serial.println(WiFi.softAPIP());
  twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN,CAN_RX_PIN,TWAI_MODE_NORMAL);
  twai_timing_config_t t=TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if(twai_driver_install(&g,&t,&f)==ESP_OK&&twai_start()==ESP_OK)logMsg(String("OK ")+FW_VERSION);else st.lastErr="TWAI init fail";
  mmc_core_init();setupWeb();diagSessionOn();
}
void loop(){canTask();canBusOffCheck();mmc_core_tick();diagTick();testTick();uint32_t ev;if(fsmQPop(ev))mmc_fsm_run(ev);if(st.recording&&flushBuf.length()>0&&millis()-lastFlush>=FLUSH_INTERVAL){lastFlush=millis();flushLog();}server.handleClient();}
