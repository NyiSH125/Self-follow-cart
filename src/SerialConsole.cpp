#include "SerialConsole.h"
#include "config.h"
#include <string.h>
#include <stdlib.h>

void SerialConsole::begin() {
    Serial.println();
    Serial.println(F("self-following cart -- v3 tabletop prototype"));
    printHelp();
}

void SerialConsole::printHelp() {
    Serial.println(F(
        "commands:\n"
        "  stop              engage software E-stop (latches)\n"
        "  resume            clear the E-stop, return to IDLE\n"
        "  follow            begin acquiring the tag, then follow\n"
        "  idle              stop following, stay powered\n"
        "  drive <lin> <ang> manual drive, -1..1 each (IDLE only)\n"
        "  halt              zero the manual command\n"
        "  uwb <a> <b>       inject anchor ranges in metres\n"
        "  uwbdrop           simulate losing the tag\n"
        "  status            state, command, gate reasons\n"
        "  sensors           raw sensor values\n"
        "  telem             toggle 5 Hz telemetry\n"
        "  help"));
}

void SerialConsole::poll() {
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            buf_[len_] = '\0';
            if (len_ > 0) handleLine(buf_);
            len_ = 0;
            return;                       // one line per call, keeps the loop fast
        }
        if (len_ < sizeof(buf_) - 1) buf_[len_++] = c;
        else len_ = 0;                    // overlong line: drop it, do not wrap
    }

    if (telemetry_ && millis() - last_telemetry_ms_ >= 200) {
        last_telemetry_ms_ = millis();
        printTelemetry();
    }
}

void SerialConsole::handleLine(char* line) {
    char* cmd = strtok(line, " ");
    if (!cmd) return;

    auto nextFloat = [](float fallback) -> float {
        const char* t = strtok(nullptr, " ");
        return t ? static_cast<float>(atof(t)) : fallback;
    };

    if (!strcmp(cmd, "stop")) {
        estop_.engage();
        Serial.println(F("E-STOP engaged (latched). 'resume' to clear."));
    } else if (!strcmp(cmd, "resume")) {
        estop_.clear();
        Serial.println(F("E-stop cleared -> IDLE. Cart will not move until 'follow'."));
    } else if (!strcmp(cmd, "follow")) {
        ctrl_.requestFollow();
        Serial.println(F("following requested"));
    } else if (!strcmp(cmd, "idle")) {
        ctrl_.requestIdle();
        Serial.println(F("idle"));
    } else if (!strcmp(cmd, "drive")) {
        const float lin = nextFloat(0.0f);
        const float ang = nextFloat(0.0f);
        ctrl_.requestManual({lin, ang});
        Serial.printf("manual drive lin=%.2f ang=%.2f (state must be IDLE/MANUAL)\n",
                      lin, ang);
    } else if (!strcmp(cmd, "halt")) {
        ctrl_.requestManualExit();
        Serial.println(F("manual command zeroed"));
    } else if (!strcmp(cmd, "uwb")) {
        const float a = nextFloat(-1.0f);
        const float b = nextFloat(a);
        if (a < 0.0f) { Serial.println(F("usage: uwb <range_a> <range_b>")); return; }
        uwb_.inject(a, b);
        Serial.printf("injected uwb a=%.2f b=%.2f\n", a, b);
    } else if (!strcmp(cmd, "uwbdrop")) {
        uwb_.drop();
        Serial.println(F("uwb dropped"));
    } else if (!strcmp(cmd, "status")) {
        printStatus();
    } else if (!strcmp(cmd, "sensors")) {
        printSensors();
    } else if (!strcmp(cmd, "telem")) {
        telemetry_ = !telemetry_;
        Serial.printf("telemetry %s\n", telemetry_ ? "on" : "off");
    } else if (!strcmp(cmd, "help")) {
        printHelp();
    } else {
        Serial.printf("unknown: %s (try 'help')\n", cmd);
    }
}

void SerialConsole::printStatus() {
    Serial.printf("state    : %s\n", CartController::stateName(last_out_.state));
    Serial.printf("estop    : %s (%s)\n",
                  estop_.engaged() ? "ENGAGED" : "clear", estop_.source());
    Serial.printf("command  : lin=%.3f ang=%.3f  wheels L=%.3f R=%.3f\n",
                  last_out_.cmd.linear, last_out_.cmd.angular,
                  last_out_.wheels.left, last_out_.wheels.right);

    Serial.print(F("gate     : "));
    const uint16_t r = last_out_.gate_reasons;
    if (!r) Serial.print(F("clear"));
    if (r & SafetyGate::Estop)         Serial.print(F("ESTOP "));
    if (r & SafetyGate::LoopOverrun)   Serial.print(F("OVERRUN "));
    if (r & SafetyGate::ObstacleStop)  Serial.print(F("OBSTACLE "));
    if (r & SafetyGate::Blind)         Serial.print(F("BLIND "));
    if (r & SafetyGate::CautionScaled) Serial.print(F("caution "));
    if (r & SafetyGate::SlewLimited)   Serial.print(F("slew "));
    Serial.println();

    const UwbFix& f = ctrl_.fix();
    Serial.printf("uwb      : range=%s%.2fm bearing=%s%.1fdeg streak=%lu\n",
                  f.haveRange() ? "" : "(none) ", f.rangeM(),
                  f.haveBearing() ? "" : "(none) ",
                  f.bearingRad() * 57.2958f,
                  static_cast<unsigned long>(f.goodFixStreak()));

    const auto p = ctrl_.odometry().pose();
    Serial.printf("odom     : x=%.2f y=%.2f hdg=%.1fdeg  enc L=%ld R=%ld%s\n",
                  p.x_m, p.y_m, p.heading_rad * 57.2958f,
                  static_cast<long>(last_snap_.enc_left_ticks),
                  static_cast<long>(last_snap_.enc_right_ticks),
                  last_out_.stall_suspected ? "  [STALL?]" : "");
}

void SerialConsole::printSensors() {
    auto show = [](const char* name, const RangeSample& s, uint32_t now) {
        if (s.valid) Serial.printf("%-8s: %.3f m (%lu ms ago)\n", name, s.meters,
                                   static_cast<unsigned long>(now - s.ts_ms));
        else         Serial.printf("%-8s: invalid\n", name);
    };
    const uint32_t now = last_snap_.now_ms;
    show("tof L",  last_snap_.tof_left,  now);
    show("tof R",  last_snap_.tof_right, now);
    show("sonar",  last_snap_.sonar,     now);

    Serial.printf("imu     : %s yaw=%.1fdeg rate=%.1fdps\n",
                  last_snap_.imu.valid ? "ok" : "invalid",
                  last_snap_.imu.yaw_deg, last_snap_.imu.yaw_rate_dps);
    Serial.printf("uwb raw : a=%.2f(%c) b=%.2f(%c)\n",
                  last_snap_.uwb.range_a_m, last_snap_.uwb.valid_a ? 'y' : 'n',
                  last_snap_.uwb.range_b_m, last_snap_.uwb.valid_b ? 'y' : 'n');
}

void SerialConsole::printTelemetry() {
    Serial.printf("[%s] lin=%+.2f ang=%+.2f | L=%+.2f R=%+.2f | uwb=%.2f | tof=%.2f/%.2f | gate=0x%02X\n",
                  CartController::stateName(last_out_.state),
                  last_out_.cmd.linear, last_out_.cmd.angular,
                  last_out_.wheels.left, last_out_.wheels.right,
                  ctrl_.fix().haveRange() ? ctrl_.fix().rangeM() : -1.0f,
                  last_snap_.tof_left.valid  ? last_snap_.tof_left.meters  : -1.0f,
                  last_snap_.tof_right.valid ? last_snap_.tof_right.meters : -1.0f,
                  last_out_.gate_reasons);
}
