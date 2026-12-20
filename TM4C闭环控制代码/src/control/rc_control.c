/* Phone RC v3: all parsing/control occurs in the cooperative main loop. */
#include <stdint.h>
#include <stdbool.h>
#include "board_config.h"
#include "bsp/board.h"
#include "control/rc_control.h"
#include "camera/camera_protocol.h"
#include "motor/motor_control.h"
#include "motor/motor_driver.h"
#include "safety/safety_manager.h"
static bool enabled,live,neutral,seqValid,fresh;
static int16_t lin,turn;
static uint32_t session,epoch,lastRc,lastStatus,frames,stops,rejects;
static uint16_t lastSeq,ackSeq;
static uint8_t lastOp,result;
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void put32(uint8_t *p,uint32_t n) { p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);p[2]=(uint8_t)(n>>16);p[3]=(uint8_t)(n>>24); }
void rc_control_init(void) {
 enabled=live=neutral=seqValid=fresh=false;lin=turn=0;session=0;epoch=1;
 lastRc=lastStatus=board_millis();frames=stops=rejects=0;lastSeq=ackSeq=0;lastOp=result=0;
 motor_ctrl_set_closed_loop(false);motor_ctrl_set_direct(0,0);
}
void rc_control_set_enabled(bool on) {
 bool wasEnabled=enabled;
 if(on && (!safety_motion_allowed()||!motor_driver_fault_inputs_clear())) { on=false; }
 motor_ctrl_set_closed_loop(on);motor_ctrl_stop();enabled=on;
 live=fresh=neutral=false;lin=turn=0;lastRc=board_millis();
 /* DISARM is idempotent: advance epoch only on an actual Armed -> Disarmed edge. */
 if(!on && wasEnabled) { if(++epoch==0) { epoch=1; } }
}
bool rc_control_enabled(void) { return enabled; }
bool rc_control_link_live(void) { return enabled && live; }
void rc_control_status(void) {
 uint8_t p[26]={0};p[0]=1;
 p[1]=(enabled?1:0)|((safety_faults()&R6_FAULT_ESTOP)?2:0)|((safety_motion_allowed() && motor_driver_power_allowed() && motor_driver_fault_inputs_clear())?4:0)|(live?8:0)|((neutral&&(uint32_t)(board_millis()-lastRc)<=R6_RC_TIMEOUT_MS)?16:0)|R6_RC_STATUS_CL_CAPABLE;
 if(enabled && motor_ctrl_get_closed_loop()) { p[1]|=R6_RC_STATUS_CL_ACTIVE; }
 p[2]=lastOp;p[3]=result;p[4]=(uint8_t)ackSeq;p[5]=(uint8_t)(ackSeq>>8);
 put32(p+6,session);put32(p+10,epoch);put32(p+14,safety_faults());put32(p+18,board_millis()-lastRc);
 p[22]=(uint8_t)lin;p[23]=(uint8_t)((uint16_t)lin>>8);p[24]=(uint8_t)turn;p[25]=(uint8_t)((uint16_t)turn>>8);
 if(session) { (void)camera_protocol_send(0,R6_REPLY_RC_STATUS,p,sizeof(p)); }
 lastStatus=board_millis();
}
void rc_control_receive(uint8_t cmd,const uint8_t *p,uint8_t len,uint16_t seq) {
 uint32_t sess,ep;uint8_t op=0;uint16_t delta;int16_t l,t;
 if(cmd==R6_CMD_RC_CONTROL) {
  if(len!=9) { return; } op=p[0];sess=get32(p+1);ep=get32(p+5);
  /* ESTOP is idempotent and accepted even while disarmed/out of session. */
  if(op==R6_RC_ESTOP) {
   if(!(safety_faults()&R6_FAULT_ESTOP)||enabled) { rc_control_set_enabled(false); }
   safety_trigger(R6_FAULT_ESTOP);safety_emergency_stop();lastOp=op;ackSeq=seq;result=0;rc_control_status();return;
  }
  if(op==R6_RC_STATUS && sess && sess!=session) {
   rc_control_set_enabled(false);session=sess;seqValid=false;
  }
 } else {
  if(cmd!=R6_CMD_RC_STATE||len!=13) { return; } sess=get32(p+5);ep=get32(p+9);
 }
 if(!sess||sess!=session) { return; }
 delta=(uint16_t)(seq-lastSeq);
 if(seqValid && (!delta||delta>=0x8000u)) { return; }
 seqValid=true;lastSeq=seq;
 if(cmd==R6_CMD_RC_STATE) {
  if(ep!=epoch||p[4]) { return; }
  l=(int16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8));t=(int16_t)((uint16_t)p[2]|((uint16_t)p[3]<<8));
  if(l < -58 || l > 58 || t < -100 || t > 100) { return; }
  lin=l;turn=t;neutral=(!l&&!t);fresh=true;lastRc=board_millis();frames++;return;
 }
 if(op==R6_RC_STATUS) { rc_control_status();return; }
 lastOp=op;ackSeq=seq;result=0;
 if(op==R6_RC_STATUS) { /* poll never arms */ }
 else if(op==R6_RC_DISARM) { rc_control_set_enabled(false); }
 else if(ep!=epoch) { result=3; }
 else if(op==R6_RC_ARM) {
  if(enabled) { /* idempotent; no target change */ }
  else if(!safety_motion_allowed()||!motor_driver_fault_inputs_clear()) { result=1; }
  else if(!neutral||(uint32_t)(board_millis()-lastRc)>R6_RC_TIMEOUT_MS) { result=2; }
  else { rc_control_set_enabled(true); }
 } else if(op==R6_RC_RESET_ESTOP) {
  rc_control_set_enabled(false);if(!safety_try_reset_estop()) { result=1; }
 } else { result=4; }
 rc_control_status();
}
void rc_control_task(void) {
 uint32_t now=board_millis();
 if(enabled && (!safety_motion_allowed()||(uint32_t)(now-lastRc)>R6_RC_TIMEOUT_MS)) {
  rc_control_set_enabled(false);stops++;rc_control_status();
 }
 if(enabled && fresh) {
  fresh=false;
  if(neutral) { motor_ctrl_stop();live=true; }
  else if(motor_ctrl_set_mix((float)lin,(float)turn)) { live=true; }
  else { rc_control_set_enabled(false);rejects++; }
 }
 if((uint32_t)(now-lastStatus)>=200u) { rc_control_status(); }
}
void rc_control_get(int16_t *l,int16_t *t,uint32_t *age,uint32_t *f,uint32_t *s,uint32_t *r) {
 if(l){*l=lin;}if(t){*t=turn;}if(age){*age=board_millis()-lastRc;}if(f){*f=frames;}if(s){*s=stops;}if(r){*r=rejects;}
}
