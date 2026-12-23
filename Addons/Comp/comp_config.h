/**
  * @file comp_config.h
  * @brief 鏉╂盯妯佺悰銉ヤ缉閹粯甯堕崣甯礄闁氨鏁?FOC 鐞涖儱浼?+ 閺堫剚婢樼€圭偞绁撮弽鍥х暰閸欏倹鏆熼敍?  * @note 1. 娴犲懎婀?motor_config.h 娑?FOC_ENABLE_COMP = 1 閺冨墎鏁撻弫鍫幢
  *       2. 閺囧瓨宕叉す鍗炲З閺?閻㈠灚婧€/缂傛牜鐖滈崳銊︽閿涘苯鍘涢崗鎶芥４閳ユ粍婀伴弶澶哥瑩鐏炵偠鐨熸导妯封偓? 妞ょ櫢绱濋柅姘辨暏 4 妞よ瀵滈棁鈧崥顖滄暏閵?  */

#ifndef COMP_CONFIG_H
#define COMP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* 1. 闁氨鏁?FOC 鐞涖儱浼╁鈧崗绛圭礄娴犵粯鍓伴悽鍨簚娑撳酣鈹嶉崝銊︽緲閸у洤褰叉径宥囨暏閿?*/
#define COMP_CURRENT_FF_EN 1 /*!< 娴溿倕寮剁憴锝堚偓锔跨瑢閸欏秶鏁搁崝鍨妫?*/
#define COMP_ANGLE_DELAY_EN 1 /*!< 閹貉冨煑娑?PWM 瀵よ埖妞傜憴鎺戝鐡掑懎澧?*/
#define COMP_PIR_6TH_EN 1 /*!< 6 濞嗭紕鏁哥拫鎰皾 SOGI 閸戝棜鐨幐顖氭珤閿涘牊濮傞崚?5/7 濞嗭紕娴夐悽鍨ウ鐠嬫劖灏濋敍?*/
#define COMP_DEADTIME_EN 1 /*!< 闁棗褰夐崳銊︻劥閸栫儤濮岀痪鑳夐崑?*/

/* 2. 閺堫剚婢樻稉鎾崇潣鐠嬪啩绱鈧崗绛圭礄娴犲懘鎷＄€?JF-閹恒垻鍌ㄩ懓?V1.1 + TYI-4008 + VCE2755Q閿涘本宕茬涵顑挎鐠囬鐤?0閿?*/
#define COMP_SPEED_SCHED_EN 1 /*!< 娴ｅ酣鈧喖鐝崚姘婢х偟娉拫鍐ㄥ */
#define COMP_SPEED_H36_EN 1 /*!< VCE2755Q 缂傛牜鐖滈崳?36 闂冭埖绁撮柅鐔峰櫍閸?*/
#define COMP_COGGING_FF_EN 1 /*!< 閸欏矂顣跺▓鐢稿▏濡插€熸祮閻?LUT + 鎼存挷绮﹂幗鈺傛憹閸撳秹顩?*/

/* 3. 閹貉冨煑娑?PWM 瀵よ埖妞傜搾鍛閸欏倹鏆?*/
#define COMP_ANGLE_DELAY_S 52.0e-6f /*!< InvPark 閸?PWM 娑擃厼绺剧粵澶嬫櫏瀵よ埖妞?(s) */

/* 4. 6 濞嗭紕鏁哥拫鎰皾 SOGI 閸戝棜鐨幐顖氭珤閸欏倹鏆?*/
#define COMP_PIR_KR 1.5f /*!< 鐠嬫劖灏熷畡鏉库偓鐓庮杻閻?(V/A) */
#define COMP_PIR_WC_RAD_S 31.4f /*!< 鐠嬫劖灏熼崡濠傜敨鐎?锠卌 = 2锜鸿矾5 Hz (rad/s) */
#define COMP_PIR_MAX_V 0.8f /*!< 閸楁洝閰辩拫鎰盁閻㈤潧甯囨潏鎾冲毉闂勬劕绠?(V) */
#define COMP_PIR_LEAD_S 150.0e-6f /*!< 6 濞喡ょ毉濞夈垻娴夋担宥堢Т閸撳秵妞傞梻?(s) */
#define COMP_PIR_MIN_LO_RPM 15.0f /*!< 娴ｅ酣鈧喐璐伴崗銉ㄦ崳閻?(rpm) */
#define COMP_PIR_MIN_HI_RPM 30.0f /*!< 娴ｅ酣鈧喐寮ч弶鍐櫢鏉烆剟鈧?(rpm) */
#define COMP_PIR_MAX_LO_RPM 1500.0f /*!< 妤傛﹢鈧喐璐伴崙楦挎崳閻?(rpm) */
#define COMP_PIR_MAX_HI_RPM 2000.0f /*!< 妤傛﹢鈧喎鐣崗銊┾偓鈧崙楦挎祮闁?(rpm) */

/* 5. 闁棗褰夐崳銊︻劥閸栫儤濮岀痪鎸庡珓閻愮櫢绱伴惄鍝ユ暩濞?(A) -> 閺堝鏅ュ璇插隘閺冨爼妫?(ns)閿涘本铆閸ф劖鐖ｆい璁冲紬閺嶅ジ鈧帒顤? *    閹广垺鏌婇弶鎸庢暭閻劌宕熼幏鎰仯閺傛粌娼弮璁圭礉閸欘亪娓堕崘娆愬灇 { 0.0f, 0.15f } 閸?{ 0.0f, 600.0f } */
#define COMP_DEADTIME_CURR_A { 0.0f, 0.040f, 0.085f, 0.280f } /*!< 濮濊灏幎妯煎殠閻㈠灚绁﹂幏鎰仯 (A) */
#define COMP_DEADTIME_TIME_NS { 0.0f, 440.0f, 565.0f, 620.0f } /*!< 濮濊灏幎妯煎殠閺冨爼妫块幏鎰仯 (ns) */
#define COMP_DEADTIME_OL_LPF_HZ 2.0f /*!< 瀵偓閻滎垱膩瀵繘鍣搁弸鍕祲閻㈠灚绁﹂弬鐟版倻閻劎娈戞担搴ㄢ偓姘焻濮濄垽顣堕悳?(Hz) */

/* 6. 閺堫剚婢樻稉鎾崇潣鐠嬪啩绱崣鍌涙殶閿涘牅绮庨悽?comp_board.c 娴ｈ法鏁ら敍?*/
#define COMP_SPEED_LOW_KP 0.028f /*!< 娴ｅ酣鈧喐顔岄柅鐔峰閻滎垱鐦笟瀣杻閻?(A/rpm) */
#define COMP_SPEED_LOW_KI 0.45f /*!< 娴ｅ酣鈧喐顔岄柅鐔峰閻滎垳袧閸掑棗顤冮惄?(A/(rpm璺痵)) */
#define COMP_SPEED_LOW_TAU_S 0.002f /*!< 娴ｅ酣鈧喐顔屽ù瀣偓鐔剁秵闁碍妞傞梻鏉戠埗閺?(s) */
#define COMP_SPEED_SCHED_LO_RPM 15.0f /*!< 娴ｅ酣鈧喖鐝崚姘娣囨繃瀵旀稉濠囨 (rpm) */
#define COMP_SPEED_SCHED_HI_RPM 35.0f /*!< 闁偓閸ョ偤绮拋銈咁杻閻╁﹦绮撻悙?(rpm) */

#define COMP_H36_AMP0_RAD 0.0021886f /*!< 36 闂冨爼娼ら幀浣哥畽閸婄厧鐔€閺?(rad) */
#define COMP_H36_AMP_K_RAD_RPM 1.675516e-6f /*!< 36 闂冨爼娈㈤柅鐔风畽閸婂吋鏋╅悳?(rad/rpm) */
#define COMP_H36_PHASE_RAD 0.948912f /*!< 36 闂冨爼娼ら幀浣稿灥閻?(rad) */
#define COMP_H36_LEAD_S 0.000157f /*!< 36 闂冭泛濮╅幀浣烘祲娴ｅ秷绉撮崜?(s) */
#define COMP_H36_FADE_LO_RPM 15.0f /*!< 濞ｂ€冲弳鐠ч鍋?(rpm) */
#define COMP_H36_FADE_HI_RPM 35.0f /*!< 濠娾剝娼堥柌宥堟崳閻?(rpm) */

#define COMP_COGGING_LEAD_S 0.001f /*!< 姒绘寧蝎閺屻儴銆冮惄闀愮秴鐡掑懎澧?(s) */
#define COMP_COGGING_FRIC_A 0.1571f /*!< 鎼存挷绮﹂棃娆愭噰閹匡箑澧犳＃鍫㈡暩濞?(A) */
#define COMP_COGGING_DEADBAND_RPM 0.2f /*!< 閹解晜鎽濋崜宥夘洯闂嗗爼鈧喐顒撮崠?(rpm) */
#define COMP_COGGING_FF_MAX_A 0.75f /*!< 姒绘寧蝎娑撳孩鎳囬幙锕€澧犳＃鍫熲偓濠氭楠?(A) */
#define COMP_COGGING_LO_FADE_LO_RPM 250.0f /*!< 娴ｅ酣顣剁悰?(1~24 闂? 濞ｂ€冲毉鐠ч鍋?(rpm) */
#define COMP_COGGING_LO_FADE_HI_RPM 450.0f /*!< 娴ｅ酣顣剁悰銊ョ暚閸忋劑鈧偓閸戦缚娴嗛柅?(rpm) */
#define COMP_COGGING_HI_FADE_LO_RPM 60.0f /*!< 妤傛﹢顣剁悰?(25~128 闂? 濞ｂ€冲毉鐠ч鍋?(rpm) */
#define COMP_COGGING_HI_FADE_HI_RPM 120.0f /*!< 妤傛﹢顣剁悰銊ョ暚閸忋劑鈧偓閸戦缚娴嗛柅?(rpm) */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* COMP_CONFIG_H */
