#include "test.h"

#include "../../src/util/config.h"
#include "cyw43_country.h"

#include <string.h>

static bool load(const char *text, struct config *cfg) {
    fake_file_put("TEST", text, strlen(text));
    return config_load_file("TEST", cfg);
}

static void missing_keys_use_defaults(void) {
    struct config cfg;
    CHECK(load("TRAVEL_SAMPLE_RATE=500\n", &cfg));
    CHECK_INT(cfg.travel_sample_rate, 500);
    CHECK_INT(cfg.imu_sample_rate, 200);
    CHECK_INT(cfg.wifi_mode, WIFI_MODE_AP);
    CHECK(strcmp(cfg.ap_ssid, "SufniDAQ") == 0);
}

static void all_keys_are_read(void) {
    struct config cfg;
    CHECK(load("WIFI_MODE=STA\r\nSTA_SSID= My Home \r\nSTA_PSK=secret123\r\nAP_SSID=Bike\r\nAP_PSK=password1\r\n"
               "NTP_SERVER=ntp.example\r\nCOUNTRY=CH\r\nTIMEZONE=CET-1CEST\r\nTRAVEL_SAMPLE_RATE=400\r\n"
               "IMU_SAMPLE_RATE=300\r\nGPS_SAMPLE_RATE=5\r\nTEMPERATURE_PERIOD=60\r\n",
               &cfg));
    CHECK_INT(cfg.wifi_mode, WIFI_MODE_STA);
    CHECK(strcmp(cfg.sta_ssid, "My Home") == 0);
    CHECK(strcmp(cfg.sta_psk, "secret123") == 0);
    CHECK(strcmp(cfg.ap_ssid, "Bike") == 0);
    CHECK(strcmp(cfg.ap_psk, "password1") == 0);
    CHECK(strcmp(cfg.ntp_server, "ntp.example") == 0);
    CHECK(strcmp(cfg.timezone, "CET-1CEST") == 0);
    CHECK_INT(cfg.country, CYW43_COUNTRY('C', 'H', 0));
    CHECK_INT(cfg.travel_sample_rate, 400);
    CHECK_INT(cfg.imu_sample_rate, 300);
    CHECK_INT(cfg.gps_sample_rate, 5);
    CHECK_INT(cfg.temperature_period_seconds, 60);
}

static void old_wifi_keys_still_work(void) {
    struct config cfg;
    CHECK(load("WIFI_MODE=STA\nSSID=home\nPSK=secret123\n", &cfg));
    CHECK(strcmp(cfg.sta_ssid, "home") == 0);
    CHECK(strcmp(cfg.sta_psk, "secret123") == 0);
}

static void timezone_name_is_looked_up(void) {
    struct config cfg;
    const char zones[] = "\"Europe/Budapest\",\"CET-1CEST,M3.5.0,M10.5.0/3\"\n\"Europe/Zurich\",\"CET-1CEST\"\n";
    fake_file_put("zones.csv", zones, strlen(zones));
    CHECK(load("TIMEZONE=Europe/Zurich\nTRAVEL_SAMPLE_RATE=250\n", &cfg));
    CHECK(strcmp(cfg.timezone, "CET-1CEST") == 0);
    CHECK_INT(cfg.travel_sample_rate, 250);
}

static void invalid_values_are_rejected(void) {
    struct config cfg = {.travel_sample_rate = 123};
    CHECK(!load("WIFI_MODE=OTHER\n", &cfg));
    CHECK(!load("AP_PSK=short\n", &cfg));
    CHECK(!load("TRAVEL_SAMPLE_RATE=0\n", &cfg));
    CHECK(!load("TRAVEL_SAMPLE_RATE=fast\n", &cfg));
    CHECK(!load("TRAVEL_SAMPLE_RATE=65536\n", &cfg));
    CHECK(!config_load_file("MISSING", &cfg));
    CHECK_INT(cfg.travel_sample_rate, 123); // a rejected file changes nothing
}

static void missing_file_is_created_with_defaults(void) {
    struct config cfg;
    CHECK(load_config());
    CHECK(fake_file_size("CONFIG") > 0);
    CHECK(config_load_file("CONFIG", &cfg));
    CHECK_INT(cfg.travel_sample_rate, 200);
    CHECK(strcmp(cfg.ap_ssid, "SufniDAQ") == 0);
}

static void uploaded_config_replaces_old_one(void) {
    struct config cfg;
    const char staged[] = "TRAVEL_SAMPLE_RATE=333\n";
    fake_file_put("CONFIG", "TRAVEL_SAMPLE_RATE=111\n", 23);
    fake_file_put("CONFIG.TMP", staged, strlen(staged));
    CHECK(config_commit_staged_file("CONFIG.TMP"));
    CHECK_INT(fake_file_size("CONFIG.TMP"), -1);
    CHECK(config_load_file("CONFIG", &cfg));
    CHECK_INT(cfg.travel_sample_rate, 333);
}

static void power_cut_while_replacing_is_recovered(void) {
    fake_file_put("CONFIG.TMP", "TRAVEL_SAMPLE_RATE=333\n", 23);
    CHECK(load_config());
    CHECK_INT(config.travel_sample_rate, 333);
    CHECK_INT(fake_file_size("CONFIG"), 23);
    CHECK_INT(fake_file_size("CONFIG.TMP"), -1);
}

static void interrupted_upload_is_ignored(void) {
    fake_file_put("CONFIG", "TRAVEL_SAMPLE_RATE=111\n", 23);
    fake_file_put("CONFIG.TMP", "TRAVEL_SAMPLE_RATE=3", 20);
    CHECK(load_config());
    CHECK_INT(config.travel_sample_rate, 111);
    CHECK_INT(fake_file_size("CONFIG.TMP"), -1);
}

static void invalid_upload_is_not_used_instead_of_missing_file(void) {
    fake_file_put("CONFIG.TMP", "TRAVEL_SAMPLE_RATE=", 19);
    CHECK(load_config());
    CHECK_INT(config.travel_sample_rate, 200);
}

static void password_may_contain_equals(void) {
    struct config cfg;
    CHECK(load("WIFI_MODE=STA\nSTA_SSID=home\nSTA_PSK=a=b=c\n", &cfg));
    CHECK(strcmp(cfg.sta_psk, "a=b=c") == 0);
}

static void trailing_text_is_rejected(void) {
    struct config cfg;
    CHECK(!load("TRAVEL_SAMPLE_RATE=200abc\n", &cfg));
}

static void impossible_sample_rate_is_rejected(void) {
    struct config cfg;
    CHECK(!load("TRAVEL_SAMPLE_RATE=65000\n", &cfg));
    CHECK(!load("TRAVEL_SAMPLE_RATE=1001\n", &cfg));
    CHECK(!load("IMU_SAMPLE_RATE=1001\n", &cfg));
    CHECK(!load("GPS_SAMPLE_RATE=11\n", &cfg));
    CHECK(load("TRAVEL_SAMPLE_RATE=1000\nIMU_SAMPLE_RATE=1000\nGPS_SAMPLE_RATE=10\nTEMPERATURE_PERIOD=65535\n", &cfg));
}

void config_tests(void) {
    RUN(missing_keys_use_defaults);
    RUN(all_keys_are_read);
    RUN(old_wifi_keys_still_work);
    RUN(timezone_name_is_looked_up);
    RUN(invalid_values_are_rejected);
    RUN(missing_file_is_created_with_defaults);
    RUN(uploaded_config_replaces_old_one);
    RUN(power_cut_while_replacing_is_recovered);
    RUN(interrupted_upload_is_ignored);
    RUN(invalid_upload_is_not_used_instead_of_missing_file);
    RUN(password_may_contain_equals);
    RUN(trailing_text_is_rejected);
    RUN(impossible_sample_rate_is_rejected);
}
