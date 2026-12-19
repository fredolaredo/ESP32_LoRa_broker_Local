#include <Arduino.h>
#include <unity.h>
#include <ArduinoJson.h>
#include "../src/influx_client.h"
#include "../src/state.h"

void setUp(void) {}
void tearDown(void) {}

// --- escapeTag ---

void test_escapeTag_no_special_chars() {
  TEST_ASSERT_EQUAL_STRING("salon", escapeTag("salon").c_str());
}

void test_escapeTag_space() {
  TEST_ASSERT_EQUAL_STRING("my\\ device", escapeTag("my device").c_str());
}

void test_escapeTag_comma() {
  TEST_ASSERT_EQUAL_STRING("a\\,b", escapeTag("a,b").c_str());
}

void test_escapeTag_equals() {
  TEST_ASSERT_EQUAL_STRING("key\\=value", escapeTag("key=value").c_str());
}

void test_escapeTag_multiple() {
  TEST_ASSERT_EQUAL_STRING("a\\ b\\,c\\=d", escapeTag("a b,c=d").c_str());
}

// --- escapeFieldString ---

void test_escapeFieldString_no_special() {
  TEST_ASSERT_EQUAL_STRING("hello", escapeFieldString("hello").c_str());
}

void test_escapeFieldString_quote() {
  TEST_ASSERT_EQUAL_STRING("say \\\"hi\\\"", escapeFieldString("say \"hi\"").c_str());
}

void test_escapeFieldString_backslash() {
  TEST_ASSERT_EQUAL_STRING("a\\\\b", escapeFieldString("a\\b").c_str());
}

// --- isDeviceAllowed ---

void test_whitelist_empty_allows_all() {
  // DEVICE_WHITELIST est "" dans config.h par défaut
  TEST_ASSERT_TRUE(isDeviceAllowed("any_device"));
}

// --- buildLineProtocol ---

void test_buildLineProtocol_simple() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"salon\",\"temperature\":21.5}");
  device = "N/A";

  String line = buildLineProtocol(doc, -45, 7.5f, 0);

  TEST_ASSERT_TRUE(line.indexOf("home,device_id=salon") == 0);
  TEST_ASSERT_TRUE(line.indexOf("temperature=21.5000") > 0);
  TEST_ASSERT_TRUE(line.indexOf("rssi=-45i") > 0);
  TEST_ASSERT_TRUE(line.indexOf("snr=7.50") > 0);
}

void test_buildLineProtocol_numeric_string_converted() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"sensor\",\"value\":\"42.3\"}");
  device = "N/A";

  String line = buildLineProtocol(doc, -60, 5.0f, 0);

  // String numérique doit être convertie en float
  TEST_ASSERT_TRUE(line.indexOf("value=42.3000") > 0);
}

void test_buildLineProtocol_non_numeric_string_quoted() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"sensor\",\"status\":\"ok\"}");
  device = "N/A";

  String line = buildLineProtocol(doc, -60, 5.0f, 0);

  TEST_ASSERT_TRUE(line.indexOf("status=\"ok\"") > 0);
}

void test_buildLineProtocol_bool() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"sensor\",\"active\":true}");
  device = "N/A";

  String line = buildLineProtocol(doc, -60, 5.0f, 0);

  TEST_ASSERT_TRUE(line.indexOf("active=true") > 0);
}

void test_buildLineProtocol_int_as_float() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"sensor\",\"count\":42}");
  device = "N/A";

  String line = buildLineProtocol(doc, -60, 5.0f, 0);

  // Les ints sont convertis en float pour le schéma InfluxDB
  TEST_ASSERT_TRUE(line.indexOf("count=42.0000") > 0);
}

void test_buildLineProtocol_with_timestamp() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"sensor\",\"temp\":20.0}");
  device = "N/A";

  uint64_t tsNs = 1712345678000000000ULL;
  String line = buildLineProtocol(doc, -60, 5.0f, tsNs);

  TEST_ASSERT_TRUE(line.endsWith(" 1712345678000000000"));
}

void test_buildLineProtocol_empty_doc_returns_empty() {
  JsonDocument doc;
  device = "N/A";

  String line = buildLineProtocol(doc, -60, 5.0f, 0);

  TEST_ASSERT_EQUAL_STRING("", line.c_str());
}

void test_buildLineProtocol_device_only_returns_empty() {
  JsonDocument doc;
  deserializeJson(doc, "{\"device\":\"sensor\"}");
  device = "N/A";

  String line = buildLineProtocol(doc, -60, 5.0f, 0);

  // Pas de fields -> ligne vide
  TEST_ASSERT_EQUAL_STRING("", line.c_str());
}

// --- buildHeartbeat ---

void test_buildHeartbeat_contains_metrics() {
  String hb = buildHeartbeat(0);

  TEST_ASSERT_TRUE(hb.indexOf("broker,device_id=ESP32_BROKER") == 0);
  TEST_ASSERT_TRUE(hb.indexOf("wifi_rssi=") > 0);
  TEST_ASSERT_TRUE(hb.indexOf("queue_depth=") > 0);
  TEST_ASSERT_TRUE(hb.indexOf("free_heap=") > 0);
  TEST_ASSERT_TRUE(hb.indexOf("uptime_s=") > 0);
}

// --- Runner ---

int main(int argc, char **argv) {
  UNITY_BEGIN();

  RUN_TEST(test_escapeTag_no_special_chars);
  RUN_TEST(test_escapeTag_space);
  RUN_TEST(test_escapeTag_comma);
  RUN_TEST(test_escapeTag_equals);
  RUN_TEST(test_escapeTag_multiple);

  RUN_TEST(test_escapeFieldString_no_special);
  RUN_TEST(test_escapeFieldString_quote);
  RUN_TEST(test_escapeFieldString_backslash);

  RUN_TEST(test_whitelist_empty_allows_all);

  RUN_TEST(test_buildLineProtocol_simple);
  RUN_TEST(test_buildLineProtocol_numeric_string_converted);
  RUN_TEST(test_buildLineProtocol_non_numeric_string_quoted);
  RUN_TEST(test_buildLineProtocol_bool);
  RUN_TEST(test_buildLineProtocol_int_as_float);
  RUN_TEST(test_buildLineProtocol_with_timestamp);
  RUN_TEST(test_buildLineProtocol_empty_doc_returns_empty);
  RUN_TEST(test_buildLineProtocol_device_only_returns_empty);

  RUN_TEST(test_buildHeartbeat_contains_metrics);

  UNITY_END();
  return 0;
}
