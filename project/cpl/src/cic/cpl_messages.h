/* Every text CarPlay shows on the CIC's screen, in one place to edit. Shared by
 * CPPlugin (src/plugin) and libcicplay (src/cic, src/net). The status line on
 * the CarPlay page joins up to five of them with " | ": libcicplay's status,
 * the display's message, then the voice, camera and sound notes.
 *
 * Only change the text between the quotes, and keep each %s (the code fills
 * it in). The display's messages are also written to plugin.log as they are.
 * Texts marked "compared" are matched by the code against the same define, so
 * editing them is safe.
 *
 * These English texts are also the keys of the translations in cpl_i18n.h: a
 * text edited here is shown in English until its row there is edited too. */
#ifndef CPL_MESSAGES_H
#define CPL_MESSAGES_H

/* ---- Page buttons (the same English as text= in CPPlugin.xml) ---- */
#define CPL_MSG_BTN_CONNECT "Connect"
#define CPL_MSG_BTN_DISCONNECT "Disconnect"
#define CPL_MSG_BTN_AUTO "Auto-open"
#define CPL_MSG_BTN_LOGS "Logging"

/* ---- Connect ---- */
#define CPL_MSG_UNSUPPORTED_VERSION "Unsupported Version" /* no profile */
#define CPL_MSG_CONNECT_USB "Connect iPhone via USB"
#define CPL_MSG_CONNECT_AUTO "Starting CarPlay..."
#define CPL_MSG_ALREADY_RUNNING "Already running"
#define CPL_MSG_START_ERROR "CarPlay failed to start"
#define CPL_MSG_THREAD_ERROR "Thread error"
#define CPL_MSG_CLOSING_WAIT "Closing..."
#define CPL_MSG_CLOSING_LIVE "Closing..."
#define CPL_MSG_CLOSING_AUDIO "Closing..."
#define CPL_MSG_CLOSING "Closing..."
#define CPL_MSG_LIB_MISSING "Corrupt Install"
#define CPL_MSG_LIB_LOAD_FAILED "Corrupt Install"
#define CPL_MSG_LIB_INCOMPATIBLE "Unsupported Install"
#define CPL_MSG_DSP_LINK_FAILED "Video link failed"
#define CPL_MSG_LOGS_OFF "Logs OFF"
#define CPL_MSG_LOGS_ON "Logs ON"

/* ---- Settings line (under the buttons): "Auto:on Log:on" ---- */
#define CPL_MSG_SET_AUTO "Auto:"
#define CPL_MSG_SET_LOG " Log:"
#define CPL_MSG_SET_ON "on"
#define CPL_MSG_SET_OFF "off"
#define CPL_MSG_AUTO_WAIT "wait"   /* auto-open starting */
#define CPL_MSG_AUTO_CRASH "crash" /* crashed during an auto start */
#define CPL_MSG_AUTO_NO_HMI "noHMI" /* HmiMain not supported */
#define CPL_MSG_AUTO_NO_USB "noUSB" /* no USB watch */
#define CPL_MSG_AUTO_PAUSE "pause" /* paused: starts failed */
/* Not a text: room for the longest settings line, from the texts above. */
#define CPL_SETTINGS_LINE_MAX                                                  \
  (sizeof(CPL_MSG_SET_AUTO) + sizeof(CPL_MSG_AUTO_WAIT) +                      \
   sizeof(CPL_MSG_SET_ON) + sizeof(CPL_MSG_SET_OFF) +                          \
   sizeof(CPL_MSG_AUTO_CRASH) + sizeof(CPL_MSG_AUTO_NO_HMI) +                  \
   sizeof(CPL_MSG_AUTO_NO_USB) + sizeof(CPL_MSG_AUTO_PAUSE) +                  \
   sizeof(CPL_MSG_SET_LOG) + 1)

/* ---- Talking to the CIC ---- */
#define CPL_MSG_CIC_NOT_RESPONDING_RETRY "Not responding, try again"
#define CPL_MSG_CIC_NOT_RESPONDING "Not responding"
#define CPL_MSG_CIC_NO_COMMUNICATION "Cannot communicate"
#define CPL_MSG_CIC_THREAD "CIC thread error"
#define CPL_MSG_HMI_THREAD "HMI thread error"
#define CPL_MSG_WRONG_HMI_THREAD "Wrong HMI thread"
#define CPL_MSG_HMIMAIN_DIFFERENT "HmiMain not compatible"
#define CPL_MSG_AUDIO_SERVICE_MISSING "No audio service"
#define CPL_MSG_SERVICE_LAYOUT "Audio service mismatch"
#define CPL_MSG_LISTENER_FAILED "Listener failed"
#define CPL_MSG_ACTION_THREAD "Wrong thread (action)"
#define CPL_MSG_CALLBACK_THREAD "Wrong thread (callback)"
#define CPL_MSG_SOURCE_REFUSED "Video source refused"
#define CPL_MSG_SOURCE_NO_ANSWER "Video source timeout"
#define CPL_MSG_SOURCE_IN_USE "Video source in use, pick another source"
#define CPL_MSG_INPUT_FAILED "Video input failed"
#define CPL_MSG_INPUT_NOT_READY "Video input not ready, try again"
#define CPL_MSG_SOURCE_LATE "Video source late, try again"
#define CPL_MSG_SOURCE_NOT_POSSIBLE "HmiMain not compatible"
#define CPL_MSG_DISC_PLAYING "Disc playing, pick another source"
#define CPL_MSG_CIC_SLOW "CIC slow, try again"
#define CPL_MSG_OPERATION_FAILED "Operation failed"

/* ---- Video helper (cicaalive) and picture ---- */
#define CPL_MSG_LIVE_MISSING "Corrupt Install"
#define CPL_MSG_LIVE_START_FAILED "Video helper failed"
#define CPL_MSG_LIVE_ENDED "Video helper ended"
#define CPL_MSG_LIVE_OTHER "Video in use"
#define CPL_MSG_LAYER_BUSY "Video layer busy"
#define CPL_MSG_PIC_LIB_OLD "Unsupported Install"
#define CPL_MSG_PIC_NO_ROUTE "No picture: no DSP route"
#define CPL_MSG_PIC_NO_LAYERMGR "No picture: no layer manager"
#define CPL_MSG_PIC_SETUP_FAILED "No picture: setup failed"
#define CPL_MSG_PIC_LAYER_REFUSED "No picture: layer refused"
#define CPL_MSG_PIC_TIMEOUT "No picture: timeout"
#define CPL_MSG_PIC_LOST "Picture lost"
#define CPL_MSG_PIC_NONE "No picture"

/* ---- Display steps ---- */
#define CPL_MSG_PLAYER_STARTED "Playing"       /* compared; never shown */
#define CPL_MSG_PLAYER_STOPPED "Stopped"       /* compared */
#define CPL_MSG_PLAYER_ERROR "Stopped (error)" /* compared */
#define CPL_MSG_PLAYER_STOPPING "Stopping..."  /* compared */
#define CPL_MSG_PLAYER_PREPARING "Preparing..."
#define CPL_MSG_PLAYER_AUDIO "Connecting audio..."
#define CPL_MSG_PLAYER_PICTURE "Preparing picture..."
#define CPL_MSG_PLAYER_WAIT "Waiting for CIC..."
#define CPL_MSG_PLAYER_UNKNOWN "Unknown player"
#define CPL_MSG_PLAYER_STILL_CLOSING "Still closing, try again"
#define CPL_MSG_PLAYER_CLOSE_PENDING "Close pending"
#define CPL_MSG_PLAYER_CLOSE_UNCONFIRMED "Close not confirmed, try again"
#define CPL_MSG_PLAYER_CLOSE_REFUSED "Close refused, try again"
#define CPL_MSG_PLAYER_CONFIRM_TIMEOUT "CIC timeout"
#define CPL_MSG_PLAYER_HELPER_ERROR "Player error"
#define CPL_MSG_PLAYER_PREPARE_TIMEOUT "Video timeout"

/* ---- Notes added to the status line (each under 64 characters) ---- */
#define CPL_MSG_NOTE_NO_CAMERA_GUARD "No camera guard"
#define CPL_MSG_NOTE_MIC_REFUSED "Microphone refused"
#define CPL_MSG_NOTE_SOUND_LOST "Sound lost, reopen CarPlay"
#define CPL_MSG_NOTE_DECODER_NO_START "No sound: decoder did not start"
#define CPL_MSG_NOTE_DECODER_FAILED "No sound: decoder failed"

/* ---- iPhone session ---- */
#define CPL_MSG_STATE_WAITING "Waiting for iPhone"
#define CPL_MSG_STATE_CONNECTED "iPhone connected"
#define CPL_MSG_STATE_VERIFIED "iPhone verified"
#define CPL_MSG_STATE_SETTING_UP "Setting up..."
#define CPL_MSG_STATE_RUNNING "CarPlay running"
#define CPL_MSG_STATE_DISCONNECTED "iPhone disconnected"
#define CPL_MSG_USB_RESTARTING "Restarting USB..."
#define CPL_MSG_NO_IPHONE "No iPhone"
#define CPL_MSG_MFI_MISSING "Invalid Certificate" /* MFi identity missing or not matching */
#define CPL_MSG_NO_DSP_ROUTE "No picture: no DSP route"
#define CPL_MSG_AIRPLAY_ERROR "Connection error"
#define CPL_MSG_IAP2_ERROR "Connection error"
#define CPL_MSG_IPHONE_NO_CONNECT "iPhone did not connect"
#define CPL_MSG_SESSION_ENDED "Session ended"
#define CPL_MSG_WL_STARTING "Starting wireless..."
#define CPL_MSG_WL_USB_ERROR "Wireless USB error"
#define CPL_MSG_WL_START_ERROR "Wireless error"
#define CPL_MSG_WL_WAITING "Waiting for iPhone..."
#define CPL_MSG_WL_BT_CONNECTED "Bluetooth connected"
#define CPL_MSG_WL_JOINED "iPhone joined Wi-Fi"
#define CPL_MSG_WL_HAS_ADDRESS "Looking for CarPlay..."
#define CPL_MSG_WL_NOT_STARTED "CarPlay did not start"
#define CPL_MSG_WL_ASKING "Starting CarPlay on iPhone..."

/* ---- Why a session ended (shown when it ends) ---- */
#define CPL_MSG_RESULT_IAP2_ENDED "iPhone disconnected"
#define CPL_MSG_RESULT_MFI_MISSING "Invalid Certificate"
#define CPL_MSG_RESULT_NO_DSP_ROUTE "No DSP route"
#define CPL_MSG_RESULT_AIRPLAY "CarPlay failed to start"
#define CPL_MSG_RESULT_WL_DONGLE "Wi-Fi dongle failed"
#define CPL_MSG_RESULT_WL_BT "Bluetooth USB failed"
#define CPL_MSG_RESULT_WL_FAILED "Wireless failed: %s" /* the step */
#define CPL_MSG_RESULT_NO_IPHONE "No iPhone in CarPlay mode"
#define CPL_MSG_RESULT_IAP2 "CarPlay failed to start"
#define CPL_MSG_RESULT_LEFT_AIRPLAY "iPhone disconnected"
#define CPL_MSG_RESULT_NO_AIRPLAY_WL "iPhone did not connect (Wi-Fi)"
#define CPL_MSG_RESULT_NO_AIRPLAY_USB "iPhone did not connect (USB)"
#define CPL_MSG_RESULT_STOPPED "Stopped"
#define CPL_MSG_RESULT_ENDED "Session ended"

#endif
