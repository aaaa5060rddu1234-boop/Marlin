/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */

#include "../../inc/MarlinConfig.h"

#include "../gcode.h"

#include "../../module/endstops.h"
#include "../../module/planner.h"
#include "../../module/stepper.h" // برای مدیریت استپ موتورها

#if HAS_HOMING_CURRENT
  #include "../../module/motion.h" // برای تنظیم و بازیابی جریان موتورها در زمان هومینگ
#endif

#if HAS_MULTI_HOTEND
  #include "../../module/tool_change.h"
#endif

#if HAS_LEVELING
  #include "../../feature/bedlevel/bedlevel.h"
#endif

#if ENABLED(SENSORLESS_HOMING)
  #include "../../feature/tmc_util.h"
#endif

#if HAS_BED_PROBE
  #include "../../module/probe.h"
#endif

#if ENABLED(BLTOUCH)
  #include "../../feature/bltouch.h"
#endif

#if ENABLED(FT_MOTION)
  #include "../../module/ft_motion.h"
#endif

#include "../../lcd/marlinui.h"

#if ENABLED(EXTENSIBLE_UI)
  #include "../../lcd/extui/ui_api.h"
#elif ENABLED(DWIN_CREALITY_LCD)
  #include "../../lcd/dwin/creality/dwin.h"
#elif ENABLED(SOVOL_SV06_RTS)
  #include "../../lcd/sovol_rts/sovol_rts.h"
#endif

#if ENABLED(LASER_FEATURE)
  #include "../../feature/spindle_laser.h"
#endif

#define DEBUG_OUT ENABLED(DEBUG_LEVELING_FEATURE)
#include "../../core/debug_out.h"

#if ENABLED(QUICK_HOME)

  // تابع هومینگ سریع محورهای X و Y به طور هم‌زمان
  static void quick_home_xy() {

    // فرض کردن موقعیت فعلی به عنوان صفر فرضی برای شروع حرکت اولیه
    motion.position.set(0.0, 0.0);
    motion.sync_plan_position();

    const int x_axis_home_dir = motion.tool_x_home_dir();

    // محاسبه سرعت حرکت قطری بر اساس کمترین سرعت هومینگ X و Y برای ایمنی بیشتر
    const float minfr = _MIN(motion.homing_feedrate(X_AXIS), motion.homing_feedrate(Y_AXIS)),
                fr_mm_s = HYPOT(minfr, minfr);

    // تنظیم جریان مخصوص هومینگ برای محورهای X و Y در صورت تعریف شدن
    TERN_(X_HAS_HOME_CURRENT, motion.set_homing_current(X_AXIS));
    #if Y_HAS_HOME_CURRENT && NONE(CORE_IS_XY, MARKFORGED_XY, MARKFORGED_YX)
      motion.set_homing_current(Y_AXIS);
    #endif

    #if ENABLED(SENSORLESS_HOMING)
      // ذخیره وضعیت StealthChop موتورهای تداخل‌سنج پیش از هومینگ بدون سنسور
      sensorless_t stealth_states {
        NUM_AXIS_LIST(
          TERN0(X_SENSORLESS, tmc_enable_stallguard(stepperX)),
          TERN0(Y_SENSORLESS, tmc_enable_stallguard(stepperY)),
          false, false, false, false, false, false, false
        )
        , TERN0(X2_SENSORLESS, tmc_enable_stallguard(stepperX2))
        , TERN0(Y2_SENSORLESS, tmc_enable_stallguard(stepperY2))
      };
    #endif

    // پرینترهای SCARA باید بر اساس مختصات زاویه‌ای هوم شوند
    #if IS_SCARA
      #if HAS_DIST_MM_ARG
        const xyze_float_t cart_dist_mm{0};
      #endif

      abce_pos_t target = planner.get_axis_positions_mm();

      target[X_AXIS] += 360 * x_axis_home_dir; // چرخش ۳۶۰ درجه بازو به سمت انداستاپ
      target[Y_AXIS] += 360 * Y_HOME_DIR;      // چرخش ۳۶۰ درجه بازو به سمت انداستاپ
      planner.buffer_segment(target OPTARG(HAS_DIST_MM_ARG, cart_dist_mm), fr_mm_s, motion.extruder);
      planner.synchronize();

    #else

      // حرکت هم‌زمان قطری با ضریب ۱.۵ برابر طول محور برای اطمینان از برخورد با سوئیچ‌ها
      motion.blocking_move_xy(1.5 * motion.max_axis_length(X_AXIS) * x_axis_home_dir, 1.5 * motion.max_axis_length(Y_AXIS) * Y_HOME_DIR, fr_mm_s);

    #endif

    // بررسی صحت عملکرد انداستاپ‌ها پس از پایان حرکت هومینگ
    endstops.validate_homing_move();

    motion.position.set(0.0, 0.0);

    // بازیابی جریان استپ موتورها به حالت عادی پرینت
    TERN_(X_HAS_HOME_CURRENT, motion.restore_homing_current(X_AXIS));
    #if Y_HAS_HOME_CURRENT && NONE(CORE_IS_XY, MARKFORGED_XY, MARKFORGED_YX)
      motion.restore_homing_current(Y_AXIS);
    #endif

    #if ENABLED(SENSORLESS_HOMING) && DISABLED(ENDSTOPS_ALWAYS_ON_DEFAULT)
      // غیرفعال کردن موقت وضعیت StallGuard و بازگرداندن استپ موتورها به مد عادی
      TERN_(X_SENSORLESS, tmc_disable_stallguard(stepperX, stealth_states.x));
      TERN_(X2_SENSORLESS, tmc_disable_stallguard(stepperX2, stealth_states.x2));
      TERN_(Y_SENSORLESS, tmc_disable_stallguard(stepperY, stealth_states.y));
      TERN_(Y2_SENSORLESS, tmc_disable_stallguard(stepperY2, stealth_states.y2));
    #endif
  }

#endif // QUICK_HOME

#if ENABLED(Z_SAFE_HOMING)

  // تابع هومینگ ایمن محور Z (انتقال نازل به وسط صفحه قبل از حرکت Z)
  inline void home_z_safely() {
    DEBUG_SECTION(log_G28, "home_z_safely", DEBUGGING(LEVELING));

    // عدم اجازه هوم کردن Z در صورتی که محورهای X یا Y هنوز هوم نشده باشند
    if (motion.homing_needed_error(_BV(X_AXIS) | _BV(Y_AXIS))) return;

    // غیرفعال کردن موقت Fixed-Time Motion در صورت فعال بودن
    TERN_(FT_MOTION, FTM_DISABLE_IN_SCOPE());

    motion.sync_plan_position();

    // تعیین نقطه امن تعریف‌شده در پیکربندی برای هوم زدن Z
    constexpr xy_float_t safe_homing_xy = { Z_SAFE_HOMING_X_POINT, Z_SAFE_HOMING_Y_POINT };
    motion.destination.set(safe_homing_xy, motion.position.z);

    // کسر کردن فاصله سنسور پروب تا نازل برای تراز دقیق روی نقطه امن
    TERN_(HOMING_Z_WITH_PROBE, motion.destination -= probe.offset_xy);

    if (motion.can_reach(motion.destination)) {

      if (DEBUGGING(LEVELING)) DEBUG_POS("home_z_safely", motion.destination);

      // آزاد کردن اکسترودر فعال برای جابجایی در پرینترهای دو نازله مستقل
      TERN_(DUAL_X_CARRIAGE, motion.idex_set_parked(false));

      TERN_(SENSORLESS_HOMING, safe_delay(500)); // وقفه کوتاه برای پایداری جریان و سنسورها

      // انتخاب فیدریت مناسب حرکت برای جابجایی قطری ایمن
      const float safe_fr = _MIN(motion.homing_feedrate(X_AXIS), motion.homing_feedrate(Y_AXIS));
      motion.blocking_move_xy(motion.destination, safe_fr); 
      
      // انجام فرآیند نهایی هومینگ فیزیکی محور Z
      motion.homeaxis(Z_AXIS);
    }
    else {
      LCD_MESSAGE(MSG_ZPROBE_OUT);
      SERIAL_ECHO_MSG(STR_ZPROBE_OUT_SER);
    }
  }

#endif // Z_SAFE_HOMING

#if ENABLED(IMPROVE_HOMING_RELIABILITY)

  // کاهش شتاب موتورها در لحظه شروع هومینگ برای افزایش چشمگیر دقت سنسورها
  motion_state_t begin_slow_homing() {
    motion_state_t motion_state{0};
    motion_state.acceleration.set(planner.settings.max_acceleration_mm_per_s2[X_AXIS],
                                  planner.settings.max_acceleration_mm_per_s2[Y_AXIS]
                                  OPTARG(DELTA, planner.settings.max_acceleration_mm_per_s2[Z_AXIS])
                               );
    planner.settings.max_acceleration_mm_per_s2[X_AXIS] = 100;
    planner.settings.max_acceleration_mm_per_s2[Y_AXIS] = 100;
    TERN_(DELTA, planner.settings.max_acceleration_mm_per_s2[Z_AXIS] = 100);
    #if ENABLED(CLASSIC_JERK)
      motion_state.jerk_state = planner.max_jerk;
      planner.max_jerk.set(0, 0 OPTARG(DELTA, 0));
    #endif
    planner.refresh_acceleration_rates();
    return motion_state;
  }

  // بازگرداندن شتاب موتورها به تنظیمات اصلی و سرعت بالای پرینت
  void end_slow_homing(const motion_state_t &motion_state) {
    planner.settings.max_acceleration_mm_per_s2[X_AXIS] = motion_state.acceleration.x;
    planner.settings.max_acceleration_mm_per_s2[Y_AXIS] = motion_state.acceleration.y;
    TERN_(DELTA, planner.settings.max_acceleration_mm_per_s2[Z_AXIS] = motion_state.acceleration.z);
    TERN_(CLASSIC_JERK, planner.max_jerk = motion_state.jerk_state);
    planner.refresh_acceleration_rates();
  }

#endif // IMPROVE_HOMING_RELIABILITY

/**
 * G28: Auto Home
 *
 * بدنه اصلی دستور G28 برای هدایت تمام یا بخشی از محورها به نقطه خانه (Home)
 */
void GcodeSuite::G28() {
  DEBUG_SECTION(log_G28, "G28", DEBUGGING(LEVELING));
  if (DEBUGGING(LEVELING)) log_machine_info();

  #if ENABLED(MARLIN_DEV_MODE)
    // حالت شبیه‌سازی نرم‌افزاری هومینگ بدون حرکت فیزیکی (مخصوص دیباگ توسعه‌دهندگان)
    if (parser.seen_test('S')) {
      LOOP_NUM_AXES(a) motion.set_axis_is_at_home((AxisEnum)a);
      motion.sync_plan_position();
      SERIAL_ECHOLNPGM("Simulated Homing");
      motion.report_position();
      return;
    }
  #endif

  // خاموش کردن فوری لیزر برای جلوگیری از سوختگی بستر در زمان فرآیند هومینگ
  #if ENABLED(LASER_FEATURE)
    planner.laser_inline.status.isPowered = false;
  #endif

  // نادیده گرفتن فرآیند هومینگ در صورت فعال بودن پارامتر O و مشخص بودن موقعیت فعلی محورها
  if (!motion.axes_should_home() && parser.seen_test('O')) {
    if (DEBUGGING(LEVELING)) DEBUG_ECHOLNPGM("> homing not needed, skip");
    return;
  }

  #if ENABLED(FULL_REPORT_TO_HOST_FEATURE)
    const M_StateEnum old_grblstate = motion.M_State_grbl;
    motion.set_and_report_grblstate(M_HOMING);
  #endif

  TERN_(DWIN_CREALITY_LCD, dwinHomingStart());
  TERN_(EXTENSIBLE_UI, ExtUI::onHomingStart());

  planner.synchronize();          // همگام‌سازی و انتظار برای به پایان رسیدن حرکت‌های در حال اجرای قبلی

  // تنظیم مجدد تایمر خاموشی خودکار استپر موتورها
  reset_stepper_timeout();

  #if NUM_AXES

    #if ENABLED(DUAL_X_CARRIAGE)
      bool IDEX_saved_duplication_state = motion.extruder_duplication;
      DualXMode IDEX_saved_mode = motion.idex_mode;
    #endif

    motion.set_soft_endstop_loose(false);  // غیرفعال کردن خطاهای محدودیت نرم‌افزاری موقت

    // ذخیره وضعیت فعال بودن تراز بستر برای بازیابی نهایی آن
    #if CAN_SET_LEVELING_AFTER_G28
      const bool leveling_restore_state = parser.boolval('L', TERN1(RESTORE_LEVELING_AFTER_G28, planner.leveling_active));
    #endif

    // لغو هرگونه کالیبراسیون در حال اجرای دستی
    TERN_(PROBE_MANUALLY, g29_in_progress = false);

    // خاموش کردن تراز بستر در طول حرکت هومینگ برای جلوگیری از اعمال اصلاحات جابجایی در کالیبراسیون
    TERN_(HAS_LEVELING, set_bed_leveling_enabled(false));

    // بازگرداندن سیستم مختصات به صفحه دو بعدی استاندارد XY
    TERN_(CNC_WORKSPACE_PLANES, workspace_plane = PLANE_XY);

    #if ENABLED(IMPROVE_HOMING_RELIABILITY)
      motion_state_t saved_motion_state = begin_slow_homing();
    #endif

    // غیرفعال کردن موقت حالت حرکتی زمان ثابت (Fixed-Time Motion)
    TERN_(FT_MOTION, FTM_DISABLE_IN_SCOPE());

    // هومینگ همواره با ابزار پیش‌فرض (Tool 0) انجام می‌شود
    #if HAS_MULTI_HOTEND
      #if DISABLED(DELTA) || ENABLED(DELTA_HOME_TO_SAFE_ZONE)
        const uint8_t old_tool_index = motion.extruder;
      #endif
      #if ENABLED(PARKING_EXTRUDER)
        const bool homed_towards_tool = old_tool_index == TERN(X_HOME_TO_MIN, 0, 1),
                   pe_final_change_must_unpark = parking_extruder_unpark_after_homing(old_tool_index, homed_towards_tool);
      #endif
      tool_change(0, true);
    #endif

    TERN_(HAS_DUPLICATION_MODE, motion.set_extruder_duplication(false));

    motion.remember_feedrate_scaling_off();

    endstops.enable(true); // فعال‌سازی کامل سنسورهای فیزیکی توقف پایانی (Endstops)

    #if HAS_Z_AXIS
      bool finalRaiseZ = false;
    #endif

    #if ENABLED(DELTA)

      constexpr bool doZ = true;

      home_delta(); // فراخوانی فرآیند مخصوص هومینگ پرینترهای دلتا

      TERN_(IMPROVE_HOMING_RELIABILITY, end_slow_homing(saved_motion_state));

    #elif ENABLED(AXEL_TPARA)

      constexpr bool doZ = true;

      home_TPARA();

    #else // سیستم‌های دکارتی (Cartesian) معمولی

      #define _UNSAFE(A) TERN0(Z_SAFE_HOMING, homeZZ && motion.axis_should_home(_AXIS(A)))

      const bool homeZZ = TERN0(HAS_Z_AXIS, parser.seen_test('Z')),
                 NUM_AXIS_LIST_(             // بررسی محورهایی که باید قبل از Z هوم شوند
                   needX = _UNSAFE(X), needY = _UNSAFE(Y), needZ = false, 
                   needI = _UNSAFE(I), needJ = _UNSAFE(J), needK = _UNSAFE(K),
                   needU = _UNSAFE(U), needV = _UNSAFE(V), needW = _UNSAFE(W)
                 )
                 NUM_AXIS_LIST_(             // مشخص کردن وضعیت نهایی هوم برای تک‌تک محورها
                   homeX = needX || parser.seen_test('X'),
                   homeY = needY || parser.seen_test('Y'),
                   homeZ = homeZZ,
                   homeI = needI || parser.seen_test(AXIS4_NAME), homeJ = needJ || parser.seen_test(AXIS5_NAME),
                   homeK = needK || parser.seen_test(AXIS6_NAME), homeU = needU || parser.seen_test(AXIS7_NAME),
                   homeV = needV || parser.seen_test(AXIS8_NAME), homeW = needW || parser.seen_test(AXIS9_NAME)
                 )
                 home_all = NUM_AXIS_GANG_(  // اگر هیچ محوری ذکر نشده باشد، کل محورها هوم می‌شوند
                      homeX == homeX, && homeY == homeX, && homeZ == homeX,
                   && homeI == homeX, && homeJ == homeX, && homeK == homeX,
                   && homeU == homeX, && homeV == homeX, && homeW == homeX
                 )
                 NUM_AXIS_LIST(
                   doX = home_all || homeX, doY = home_all || homeY, doZ = home_all || homeZ,
                   doI = home_all || homeI, doJ = home_all || homeJ, doK = home_all || homeK,
                   doU = home_all || homeU, doV = home_all || homeV, doW = home_all || homeW
                 );

      #if !HAS_Y_AXIS
        constexpr bool doY = false;
      #endif

      #if HAS_Z_AXIS

        UNUSED(needZ);

        // در برخی مکانیزم‌ها (مثل هومینگ به حداکثر فاصله)، محور Z ابتدا هوم می‌شود
        if (TERN0(HOME_Z_FIRST, doZ)) motion.homeaxis(Z_AXIS);

        const bool seenR = parser.seenval('R');

        // محاسبه ارتفاع امن بلند شدن محور Z برای جلوگیری از کشیده شدن نازل روی بستر
        float z_homing_height = seenR ? parser.value_linear_units() : Z_CLEARANCE_FOR_HOMING;

        const bool may_skate = seenR || NUM_AXIS_ANY(doX, doY, TERN0(Z_SAFE_HOMING, doZ), doI, doJ, doK, doU, doV, doW);

        if (seenR && z_homing_height == 0) {
          if (DEBUGGING(LEVELING)) DEBUG_ECHOLNPGM("R0 = No Z raise");
        }
        else {
          bool with_probe = ENABLED(HOMING_Z_WITH_PROBE);
          if (seenR || !(motion.z_min_trusted || motion.axis_should_home(Z_AXIS))) {
            z_homing_height += motion.position.z;
            with_probe = false;
          }

          if (may_skate) {
            // اعمال ارتفاع امن زد قبل از شروع هرگونه حرکت افقی روی بستر
            if (DEBUGGING(LEVELING)) DEBUG_ECHOLNPGM("Raise Z before homing:");
            motion.do_z_clearance(z_homing_height, with_probe);
          }
        }

        // راه‌اندازی اولیه ماژول BLTouch قبل از هر حرکت افقی در صورت فعال بودن
        TERN_(BLTOUCH, if (may_skate) bltouch.init());

      #endif // HAS_Z_AXIS

      // استفاده از ویژگی هوم هم‌زمان و قطری XY در صورت فعال بودن آن در فریم‌ور
      TERN_(QUICK_HOME, if (doX && doY) quick_home_xy());

      #if HAS_Y_AXIS
        // هوم کردن محور Y پیش از X (در صورت اعمال تنظیم مربوطه)
        if (ENABLED(HOME_Y_BEFORE_X) && (doY || TERN0(CODEDEPENDENT_XY_HOMING, doX)))
          motion.homeaxis(Y_AXIS);
      #endif

      // هوم کردن محور X
      #if HAS_X_AXIS
        if (doX || (doY && ENABLED(CODEDEPENDENT_XY_HOMING) && DISABLED(HOME_Y_BEFORE_X))) {
          #if ENABLED(DUAL_X_CARRIAGE)
            motion.idex_home_x();
          #else

            #if ENABLED(SCARA) && DISABLED(HOME_Y_BEFORE_X)
              DISABLE_AXIS_Y(); // آزاد کردن بازوی فرعی برای جلوگیری از گیر کردن مکانیکی در حین حرکت شانه
            #endif

            motion.homeaxis(X_AXIS);
          #endif
        }
      #endif // HAS_X_AXIS

      #if ALL(FOAMCUTTER_XYUV, HAS_I_AXIS)
        if (doI) motion.homeaxis(I_AXIS);
      #endif

      #if HAS_Y_AXIS
        // هوم کردن محور Y پس از X
        if (DISABLED(HOME_Y_BEFORE_X) && doY) motion.homeaxis(Y_AXIS);
      #endif

      #if ALL(FOAMCUTTER_XYUV, HAS_J_AXIS)
        if (doJ) motion.homeaxis(J_AXIS);
      #endif

      TERN_(IMPROVE_HOMING_RELIABILITY, end_slow_homing(saved_motion_state));

      #if ENABLED(FOAMCUTTER_XYUV)

        if (doZ) motion.set_axis_is_at_home(Z_AXIS);

      #elif HAS_Z_AXIS

        // هوم کردن نهایی محور Z به عنوان آخرین مرحله
        #if DISABLED(HOME_Z_FIRST)
          if (doZ) {
            #if ANY(Z_MULTI_ENDSTOPS, Z_STEPPER_AUTO_ALIGN)
              stepper.set_all_z_lock(false);
              stepper.set_separate_multi_axis(false);
            #endif

            #if ENABLED(Z_SAFE_HOMING)
              // پارامتر H موقعیت فعلی نازل را برای پروب زدن در همان نقطه حفظ می‌کند
              if (!parser.seen_test('H'))
                home_z_safely();
              else
                motion.homeaxis(Z_AXIS);
            #else
              motion.homeaxis(Z_AXIS);
            #endif

            #if ANY(Z_HOME_TO_MIN, ALLOW_Z_AFTER_HOMING)
              finalRaiseZ = true;
            #endif
          }
        #endif

        SECONDARY_AXIS_CODE(
          if (doI) motion.homeaxis(I_AXIS),
          if (doJ) motion.homeaxis(J_AXIS),
          if (doK) motion.homeaxis(K_AXIS),
          if (doU) motion.homeaxis(U_AXIS),
          if (doV) motion.homeaxis(V_AXIS),
          if (doW) motion.homeaxis(W_AXIS)
        );

      #endif // HAS_Z_AXIS

      motion.sync_plan_position();

    #endif // !DELTA && !AXEL_TPARA

    // بازیابی وضعیت حالت کپی‌سازی در معماری‌های دو نازل مستقل (IDEX) پس از هومینگ
    #if ENABLED(DUAL_X_CARRIAGE)
      if (motion.idex_is_duplicating()) {
        TERN_(IMPROVE_HOMING_RELIABILITY, saved_motion_state = begin_slow_homing());
        motion.idex_home_x();
        motion.idex_mode = IDEX_saved_mode;
        motion.set_extruder_duplication(IDEX_saved_duplication_state);
        TERN_(IMPROVE_HOMING_RELIABILITY, end_slow_homing(saved_motion_state));
      }
    #endif // DUAL_X_CARRIAGE

    endstops.not_homing(); // خروج از فرآیند فعال هومینگ و رفتن به حالت عادی

    // پاک کردن وضعیت پولینگ سوئیچ‌های تداخل‌سنج TMC
    TERN_(SPI_ENDSTOPS, endstops.clear_endstop_state());

    // انتقال نازل به ارتفاع امن نهایی برای استفاده آزادانه از بستر حرکتی
    TERN_(DELTA_HOME_TO_SAFE_ZONE, motion.blocking_move_z(delta_clip_start_height));

    #if HAS_Z_AXIS
      if (finalRaiseZ) motion.do_move_after_z_homing();
    #endif

    // فعال‌سازی مجدد تراز هوشمند صفحه پرینت در صورت درخواست کاربر یا تنظیمات پیش‌فرض
    TERN_(CAN_SET_LEVELING_AFTER_G28, if (leveling_restore_state) set_bed_leveling_enabled());

    // بازیابی نازل و اکسترودر فعال اصلی قبل از شروع پروسه هوم
    #if HAS_MULTI_HOTEND && (DISABLED(DELTA) || ENABLED(DELTA_HOME_TO_SAFE_ZONE))
      tool_change(old_tool_index, TERN(PARKING_EXTRUDER, !pe_final_change_must_unpark, DISABLED(DUAL_X_CARRIAGE)));
    #endif

    // انتقال نهایی نازل به نقطه پارک مشخص‌شده پس از اتمام موفقیت‌آمیز G28
    #ifdef XY_AFTER_HOMING
      if (!motion.axes_should_home(_BV(X_AXIS) | _BV(Y_AXIS)))
        motion.blocking_move(xy_pos_t(XY_AFTER_HOMING));
    #endif

    motion.restore_feedrate_and_scaling();

    if (ENABLED(NANODLP_Z_SYNC) && (ENABLED(NANODLP_ALL_AXIS) || TERN0(HAS_Z_AXIS, doZ)))
      SERIAL_ECHOLNPGM(STR_Z_MOVE_COMP);

  #endif // NUM_AXES

  ui.refresh(); // بروزرسانی نمایشگر LCD پرینتر سه بعدی

  TERN_(SOVOL_SV06_RTS, RTS_MoveAxisHoming());
  TERN_(DWIN_CREALITY_LCD, dwinHomingDone());
  TERN_(EXTENSIBLE_UI, ExtUI::onHomingDone());

  motion.report_position(); // گزارش مختصات موقعیت نهایی به هاست (کلاینت)

  TERN_(FULL_REPORT_TO_HOST_FEATURE, motion.set_and_report_grblstate(old_grblstate));

  // اجرای روتین‌های دلخواه پس از هومینگ در صورت تعریف شدن کدهای سفارشی
  #ifdef EVENT_GCODE_AFTER_HOMING
    gcode.process_subcommands_now(F(EVENT_GCODE_AFTER_HOMING));
  #endif

}
