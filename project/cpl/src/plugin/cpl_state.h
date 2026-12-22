#ifndef CPL_STATE_H
#define CPL_STATE_H
/* CarPlay's display state machine. Derived from AAPlugin's IbaState (iba_state.h, PolyForm
 * Noncommercial, josemalm32), without its video steps: the DSP writes the picture into our own
 * layermanager displayable, so there is no file, no video connection and no StartVideo.
 * Not shared with AAPlugin.
 *   start: audio connection 0x80 (CarPlay's media, DRA300 decoder 3) -> show (cicaalive, cicplay_rgb_start)
 *   start while 0x31 (Siri or a call) is ours (audio_later): show first, request 0x80 once 0x31 is released, so
 *          starting the display does not cut off active voice audio.
 *   stop:  hide (RGB route stopped, HMI list back) -> release 0x80
 * The media connection stays held while the display runs. */
enum CplOp { CPL_OP_CHECK=0, CPL_OP_AUDIO, CPL_OP_SHOW, CPL_OP_HIDE, CPL_OP_RELEASE,
 CPL_OP_WAIT, CPL_OP_PLAYING, CPL_OP_DONE, CPL_OP_FAILED };
/* Single HMI-thread owner. Separate flags retain late ACKs during teardown.
 * Expiry blocks progression; it never pretends a remote request was cancelled.
 * SHOW and HIDE are ours: answered inside the step, never pending. */
struct CplState {
 int ready, stopping, failed;
 int audio_later;   /* 0x80 is not asked for yet: 0x31 is in use */
 int sent[5], result[5]; unsigned handles[5]; long issued_at[5];
 CplState():ready(0),stopping(0),failed(0),audio_later(0) {
  for(int i=0;i<5;++i){sent[i]=result[i]=0;handles[i]=0;issued_at[i]=0;}
 }
 int owns_resources() const {
  return sent[CPL_OP_AUDIO] && result[CPL_OP_AUDIO]!=-1 && result[CPL_OP_RELEASE]!=1;
 }
 void checked(){ready=1;}
 int untouched() const {
  for(int i=1;i<5;++i)if(sent[i])return 0;
  return !stopping&&!failed;
 }
 int restart() {
  if(!ready||pending()||owns_resources())return 0;
  if(sent[CPL_OP_SHOW]&&!sent[CPL_OP_HIDE])return 0;
  *this=CplState();ready=1;return 1;
 }
 int pending() const {
  for(int i=1;i<5;++i) if(sent[i]&&!result[i])return 1;
  return 0;
 }
 CplOp next() const {
  if(!ready)return CPL_OP_CHECK;
  if(stopping) {
   /* First, whatever is still unanswered: the HMI gets its screen back at once. */
   if(sent[CPL_OP_SHOW]&&!sent[CPL_OP_HIDE])return CPL_OP_HIDE;
   if(pending())return CPL_OP_WAIT;
   if(result[CPL_OP_AUDIO]==1&&!sent[CPL_OP_RELEASE])return CPL_OP_RELEASE;
   if(sent[CPL_OP_RELEASE]&&result[CPL_OP_RELEASE]!=1)return CPL_OP_FAILED;
   return CPL_OP_DONE;
  }
  if(failed)return CPL_OP_FAILED;
  if(pending())return CPL_OP_WAIT;
  if(!sent[CPL_OP_AUDIO]&&!audio_later)return CPL_OP_AUDIO;
  if(!sent[CPL_OP_SHOW])return CPL_OP_SHOW;
  return CPL_OP_PLAYING;
 }
 int issue(CplOp op,unsigned handle,long now) {
  if(op<CPL_OP_AUDIO||op>CPL_OP_RELEASE||next()!=op||sent[op])return 0;
  sent[op]=1;handles[op]=handle;issued_at[op]=now;return 1;
 }
 int ack(CplOp op,unsigned handle,int ok) {
  if(op<CPL_OP_AUDIO||op>CPL_OP_RELEASE||!sent[op]||result[op]||handles[op]!=handle)return 0;
  result[op]=ok?1:-1;if(!ok)failed=1;return 1;
 }
 /* A release that was refused or not answered, sent once more: only the new handle's answer counts. */
 void release_again(unsigned handle,long now) {
  handles[CPL_OP_RELEASE]=handle;issued_at[CPL_OP_RELEASE]=now;result[CPL_OP_RELEASE]=0;
 }
 /* Given up: the bookkeeping lets go of the connection (the CIC may still list it). */
 void release_drop(){if(sent[CPL_OP_RELEASE])result[CPL_OP_RELEASE]=1;}
 void expire(long now) {
  for(int i=1;i<5;++i)if(sent[i]&&!result[i]&&(unsigned long)(now-issued_at[i])>10000UL)failed=1;
 }
};
#endif
