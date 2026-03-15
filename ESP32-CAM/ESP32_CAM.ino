#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"

// Connect to ESP32 BOT hotspot
const char* ssid = "ESP32_BOT";
const char* password = "12345678";

// Static IP so dashboard always finds camera
IPAddress local_IP(192,168,4,2);
IPAddress gateway(192,168,4,1);
IPAddress subnet(255,255,255,0);


// -------- AI Thinker ESP32-CAM PINS --------

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22


httpd_handle_t camera_httpd = NULL;


// -------- CAMERA STREAM HANDLER --------

static esp_err_t stream_handler(httpd_req_t *req)
{
  camera_fb_t * fb = NULL;
  esp_err_t res = ESP_OK;

  res = httpd_resp_set_type(req,
        "multipart/x-mixed-replace;boundary=frame");

  while(true)
  {

    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed, retrying...");
      delay(100);
      fb = esp_camera_fb_get();   // one retry before giving up
      if (!fb) return ESP_FAIL;
    }

    char buf[64];

    size_t hlen = snprintf(buf,64,
      "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
      fb->len);

    res = httpd_resp_send_chunk(req, buf, hlen);

    if(res == ESP_OK)
      res = httpd_resp_send_chunk(req,
              (const char *)fb->buf,
              fb->len);

    if(res == ESP_OK)
      res = httpd_resp_send_chunk(req,"\r\n",2);

    esp_camera_fb_return(fb);

    if(res != ESP_OK)
      break;
  }

  return res;
}


// -------- START HTTP SERVER --------

void startCameraServer()
{
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();

  httpd_uri_t stream_uri = {
      .uri       = "/stream",
      .method    = HTTP_GET,
      .handler   = stream_handler,
      .user_ctx  = NULL
  };

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
      httpd_register_uri_handler(camera_httpd, &stream_uri);
  }
}


// -------- SETUP --------

void setup()
{
  Serial.begin(115200);
  Serial.println();

  camera_config_t config;

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;


  if(psramFound()){
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 12;
    config.fb_count     = 1;  // Fixed: 2 buffers caused stale-lock on stream crash
  }
  else{
    config.frame_size   = FRAMESIZE_QQVGA;
    config.jpeg_quality = 16;
    config.fb_count     = 1;
  }


  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("Camera init failed");
    return;
  }


  // Connect to ESP32 BOT hotspot
  WiFi.config(local_IP, gateway, subnet);
  WiFi.begin(ssid, password);

  Serial.print("Connecting to rover WiFi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("Camera connected!");

  startCameraServer();

  Serial.print("Camera Stream: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/stream");
}


// -------- LOOP --------

void loop() {
  // WiFi watchdog: reconnect if dropped
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi lost, reconnecting...");
    WiFi.disconnect();
    WiFi.config(local_IP, gateway, subnet);
    WiFi.begin(ssid, password);

    unsigned long t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < 10000) {
      delay(500);
      Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\nReconnected!");
      // Restart HTTP server if it died
      if (camera_httpd == NULL) {
        startCameraServer();
        Serial.println("Camera server restarted.");
      }
    } else {
      Serial.println("\nReconnect failed, will retry...");
    }
  }

  delay(5000);
}