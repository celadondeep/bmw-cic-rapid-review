#ifndef CIC_AUTO_PLAYER_H
#define CIC_AUTO_PLAYER_H
/* HMI-thread-only policy. No sleep, native calls, retries or guessed ACKs here.
 * Backend is the real IBA adapter or the deterministic host test adapter.
 * From AAPlugin, on CarPlay's own state machine (cpl_state.h): no longer AAPlugin's file. */
enum AutoPhase { AUTO_IDLE, AUTO_STARTING, AUTO_PLAYING, AUTO_STOPPING, AUTO_BLOCKED };
struct AutoPlayer {
 int phase,mode,last_op,error;
 long since,step_since,playing_since;
 char reason[160];
 void reset(){phase=AUTO_IDLE;mode=0;last_op=-1;error=0;since=step_since=playing_since=0;reason[0]=0;}
 int active()const{return phase==AUTO_STARTING||phase==AUTO_PLAYING||phase==AUTO_STOPPING;}
 static void copy(char* to,const char* from,unsigned cap){unsigned i=0;for(;from&&from[i]&&i+1<cap;++i)to[i]=from[i];to[i]=0;}
 template<class B> bool begin(B& b,int selected,long now){
  if(selected<0||selected>2){b.message(CPL_MSG_PLAYER_UNKNOWN);return false;}
  if(active()||b.busy()) {b.message(CPL_MSG_PLAYER_STILL_CLOSING);return false;}
  if(!b.preflight(selected))return false;
  if(b.state().ready&&!b.state().untouched()&&!b.restart()) {
   b.message(CPL_MSG_PLAYER_CLOSE_PENDING);return false;
  }
  mode=selected;b.select(mode);phase=AUTO_STARTING;last_op=-1;error=0;reason[0]=0;
  since=step_since=now;b.message(CPL_MSG_PLAYER_PREPARING);return true;
 }
 template<class B> void stop(B& b,long now){
  if(phase!=AUTO_STOPPING){phase=AUTO_STOPPING;since=now;last_op=-1;}
  b.message(CPL_MSG_PLAYER_STOPPING);
 }
 template<class B> void fail(B& b,const char* why,long now){
  copy(reason,why,sizeof reason);error=1;stop(b,now);
 }
 template<class B> void tick(B& b,long now){
  if(!active())return;
  CplState& s=b.state();
  if(phase==AUTO_STOPPING){
   if(!b.held()) {phase=AUTO_IDLE;b.message(error?(reason[0]?reason:CPL_MSG_PLAYER_ERROR):CPL_MSG_PLAYER_STOPPED);return;}
   if((unsigned long)(now-since)>30000UL){phase=AUTO_BLOCKED;b.message(CPL_MSG_PLAYER_CLOSE_UNCONFIRMED);return;}
   b.step(1,now);
   if(s.next()==CPL_OP_FAILED&&!s.pending()) {phase=AUTO_BLOCKED;b.message(CPL_MSG_PLAYER_CLOSE_REFUSED);return;}
   if(s.next()==CPL_OP_DONE&&!b.held()){phase=AUTO_IDLE;b.message(error?(reason[0]?reason:CPL_MSG_PLAYER_ERROR):CPL_MSG_PLAYER_STOPPED);}
   return;
  }
  s.expire(now);
  if(s.failed){fail(b,s.pending()?CPL_MSG_PLAYER_CONFIRM_TIMEOUT:b.last_message(),now);return;}
  if(phase==AUTO_PLAYING){
   int child=b.helper_status();
   if(child>0){if(child==2)fail(b,CPL_MSG_PLAYER_HELPER_ERROR,now);else stop(b,now);return;}
   if(!b.unlimited()&&(unsigned long)(now-playing_since)>60000UL){stop(b,now);return;}
   if(s.next()==CPL_OP_AUDIO)b.step(0,now);   // a start under 0x31: the audio comes after the picture
   return;
  }
  if(!s.ready){
   b.prepare();
   if(!s.ready)fail(b,b.last_message(),now);
   return;
  }
  CplOp op=s.next();
  if(op!=last_op){last_op=op;step_since=now;}
  if((unsigned long)(now-step_since)>12000UL){fail(b,CPL_MSG_PLAYER_PREPARE_TIMEOUT,now);return;}
  if(op==CPL_OP_PLAYING){phase=AUTO_PLAYING;playing_since=now;b.message(CPL_MSG_PLAYER_STARTED);return;}
  if(op==CPL_OP_FAILED){fail(b,b.last_message(),now);return;}
  // One request per tick; a pending ACK/deck never causes duplicate native sends.
  b.step(0,now);
  if(s.failed){fail(b,b.last_message(),now);return;}
  // The show step was the last one: playing in the same tick. The next one can wait seconds in HmiMain's executor
  // while the CIC starts, and the page with its keys would wait with it.
  if(s.next()==CPL_OP_PLAYING){phase=AUTO_PLAYING;playing_since=now;b.message(CPL_MSG_PLAYER_STARTED);return;}
  switch(s.next()) {
   case CPL_OP_AUDIO:b.message(CPL_MSG_PLAYER_AUDIO);break;
   case CPL_OP_SHOW:b.message(CPL_MSG_PLAYER_PICTURE);break;
   case CPL_OP_WAIT:b.message(CPL_MSG_PLAYER_WAIT);break;
   default:break;
  }
 }
};
#endif
