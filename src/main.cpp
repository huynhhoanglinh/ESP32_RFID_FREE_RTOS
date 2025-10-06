#include <Arduino.h>
#include <MFRC522.h>
#include <SPI.h>
#include <LiquidCrystal_I2C.h>

// ---------- Định nghĩa chân ----------
#define ADD     16
#define DELETE  17
#define SS      5
#define RS      4
#define RELAY   14
#define BUZZER  13
#define QUEUE_LCD_SIZE 3 // Kích thước queue cho LCD

// ---------- Enum trạng thái ----------
enum Mode {IDLE, WAIT_ADD, WAIT_DELETE};

// ---------- Struct lưu dữ liệu RFID (dùng để gửi qua Queue) ----------
typedef struct {
  byte UID_current[4];    // UID hiện tại
  bool state;             // trạng thái: hợp lệ/thành công/không tìm thấy
  Mode mode_state;        // mode hiện tại của hệ thống (để LCD hiển thị)
} RFID_DATA;

// ---------- Khởi tạo object ----------
MFRC522 rfid(SS, RS);              // RFID
LiquidCrystal_I2C lcd(0x27,16,2);  // LCD I2C

// ---------- Queue và Semaphore ----------
StaticQueue_t xStaticQueue_LCD;
QueueHandle_t xQueue_LCD;
uint8_t ucQueueStorage_LCD[sizeof(RFID_DATA)*QUEUE_LCD_SIZE];

SemaphoreHandle_t xBinarySemaphore_Buzzer;
SemaphoreHandle_t xBinarySemaphore_Relay;

StaticQueue_t xStaticQueue_Button;
QueueHandle_t xQueue_Button;
uint8_t ucQueueStorage_Button[sizeof(Mode)*1];

// Semaphore Binary để thông báo Task LCD đã hoàn thành hiển thị kết quả
SemaphoreHandle_t xBinarySemaphore_LCD_Done; 

// ---------- Bảng UID hiện tại ----------
byte empty_uid[4] = {0,0,0,0};
byte table_uid[10][4]; 

// ---------- Khai báo nguyên hàm ----------
int find_uid(byte* uid1, int count);
bool add_uid(byte* uid1);
bool delete_uid(byte* uid1);
String byteArrayToString(byte* uid, int length);

// ==================== ISR nút nhấn ====================
void IRAM_ATTR isr_button(void* arg) {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  int pin = (int) arg;
  Mode mode;

  if(pin == ADD) {
    mode = WAIT_ADD;
  } else if(pin == DELETE) {
    mode = WAIT_DELETE;
  } else return;

  // Ghi đè vào Queue để Task RFID nhận được lệnh mới nhất
  xQueueOverwriteFromISR(xQueue_Button, &mode, &xHigherPriorityTaskWoken);

  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// ==================== Task RFID ====================
void task_rfid(void* pvParameters) {
  RFID_DATA rfid_data_local;
  rfid_data_local.mode_state = IDLE;// Khởi đầu ở mode IDLE
  Mode mode;
  bool idle_display_sent = false; // Cờ báo đã gửi thông báo IDLE lần đầu

  // Gửi thông báo IDLE ban đầu lên LCD
  rfid_data_local.state = false;
  xQueueSend(xQueue_LCD, &rfid_data_local, portMAX_DELAY);
  idle_display_sent = true;

  while(1) {
    // 1. Nhận mode từ nút nhấn
    if(xQueueReceive(xQueue_Button, &mode, 0) == pdTRUE) {
      if(rfid_data_local.mode_state != mode) { // Chỉ thay đổi nếu khác mode hiện tại
          rfid_data_local.mode_state = mode;
          // Thông báo trạng thái chờ lên LCD
          rfid_data_local.state = false;
          xQueueSend(xQueue_LCD, &rfid_data_local, portMAX_DELAY);
          idle_display_sent = false; // Reset cờ
          Serial.printf("Mode changed to %s\n", mode == WAIT_ADD ? "WAIT_ADD" : "WAIT_DELETE");
      }
    }

    if(rfid_data_local.mode_state == IDLE) {
      // 2. IDLE mode (Kiểm tra thẻ)
      
      // Nếu LCD đã hoàn thành hiển thị kết quả và Task RFID đang ở IDLE, 
      // gửi lại thông báo "Mời quét thẻ..."
      if(!idle_display_sent) {
          rfid_data_local.state = false;
          xQueueSend(xQueue_LCD, &rfid_data_local, 0); 
          idle_display_sent = true;
      }
      
      // Kiểm tra thẻ mới
      if(!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
        vTaskDelay(100 / portTICK_PERIOD_MS);
        continue;
      }

      // Lưu UID vừa quét
      for(int i=0;i<4;i++) rfid_data_local.UID_current[i] = rfid.uid.uidByte[i];
      Serial.print("Card scanned: "); Serial.println(byteArrayToString(rfid_data_local.UID_current,4));

      // Kiểm tra UID
      if(find_uid(rfid_data_local.UID_current, 10) == -1) {
        rfid_data_local.state = false;
        xSemaphoreGive(xBinarySemaphore_Buzzer); // sai -> hú còi
        Serial.println("Invalid card. Buzzer activated.");
      } else {
        rfid_data_local.state = true;
        xSemaphoreGive(xBinarySemaphore_Relay); // hợp lệ -> bật relay
        Serial.println("Valid card. Relay activated.");
      }

      // Gửi kết quả lên LCD
      xQueueSend(xQueue_LCD, &rfid_data_local, portMAX_DELAY);

      rfid.PICC_HaltA(); // dừng giao tiếp thẻ
      idle_display_sent = false; // Đánh dấu cần gửi lại thông báo IDLE sau khi kết thúc hiển thị kết quả

      // Chờ cho Task LCD hoàn thành hiển thị kết quả (thông qua Semaphore)
      xSemaphoreTake(xBinarySemaphore_LCD_Done, 3000 / portTICK_PERIOD_MS); 
    }
    else if(rfid_data_local.mode_state == WAIT_ADD || rfid_data_local.mode_state == WAIT_DELETE) {
      // 3. WAIT_ADD/WAIT_DELETE mode (Xử lý thêm/xóa thẻ)
      
      // Chờ thẻ
      if(!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
        vTaskDelay(100 / portTICK_PERIOD_MS);
        continue;
      }

      for(int i=0;i<4;i++) rfid_data_local.UID_current[i] = rfid.uid.uidByte[i];

      if(rfid_data_local.mode_state == WAIT_ADD) {
        rfid_data_local.state = add_uid(rfid_data_local.UID_current);
        Serial.printf("Attempting ADD. Result: %s\n", rfid_data_local.state ? "SUCCESS" : "FAIL/EXISTED/FULL");
      }
      else {
        rfid_data_local.state = delete_uid(rfid_data_local.UID_current);
        Serial.printf("Attempting DELETE. Result: %s\n", rfid_data_local.state ? "SUCCESS" : "FAIL/NOT FOUND");
      }

      // Gửi kết quả lên LCD
      xQueueSend(xQueue_LCD, &rfid_data_local, portMAX_DELAY);

      rfid.PICC_HaltA();
      rfid_data_local.mode_state = IDLE; // reset về IDLE sau khi xử lý

      // Chờ cho Task LCD hoàn thành hiển thị kết quả (thông qua Semaphore)
      xSemaphoreTake(xBinarySemaphore_LCD_Done, 3000 / portTICK_PERIOD_MS); 
      idle_display_sent = false;
    }

    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

// ==================== Task LCD ====================
void task_lcd(void* pvParameters) {
  RFID_DATA data_from_queue; 
  while(1) {
    if(xQueueReceive(xQueue_LCD, &data_from_queue, portMAX_DELAY) == pdTRUE) {
      lcd.clear();
      
      if(data_from_queue.mode_state == IDLE) {
        if(!data_from_queue.state) { 
          // Trạng thái chờ/Reset sau kết quả
          lcd.setCursor(0,0);
          lcd.print("Moi quet the...");
        } else { 
          // Hiển thị kết quả hợp lệ/không hợp lệ
          lcd.setCursor(0,0);
          lcd.print("UID: ");
          lcd.print(byteArrayToString(data_from_queue.UID_current,4));
          lcd.setCursor(0,1);
          lcd.print(find_uid(data_from_queue.UID_current, 10) != -1 ? "The hop le" : "The KHONG hop le");
          
          // Chờ 2 giây để người dùng xem kết quả
          vTaskDelay(2000 / portTICK_PERIOD_MS); 
        }
      }
      else if(data_from_queue.mode_state == WAIT_ADD) {
        if(!data_from_queue.state) {
            // Hiển thị thông báo chờ
            lcd.setCursor(0,0); lcd.print("Dang them the...");
            lcd.setCursor(0,1); lcd.print("Quet the vao");
        } else {
            // Hiển thị kết quả ADD
            lcd.setCursor(0,0);
            lcd.print("Them thanh cong");
            lcd.setCursor(0,1);
            lcd.print(byteArrayToString(data_from_queue.UID_current,4));
            vTaskDelay(2000 / portTICK_PERIOD_MS); 
        }
      }
      else if(data_from_queue.mode_state == WAIT_DELETE) {
        if(!data_from_queue.state) {
            // Hiển thị thông báo chờ
            lcd.setCursor(0,0); lcd.print("Dang xoa the...");
            lcd.setCursor(0,1); lcd.print("Quet the vao");
        } else {
            // Hiển thị kết quả DELETE
            lcd.setCursor(0,0);
            lcd.print("Xoa thanh cong");
            lcd.setCursor(0,1);
            lcd.print(byteArrayToString(data_from_queue.UID_current,4));
            vTaskDelay(2000 / portTICK_PERIOD_MS); 
        }
      }
      
      // Sau khi hiển thị xong kết quả (sau delay), nhả semaphore
      xSemaphoreGive(xBinarySemaphore_LCD_Done); 
    }
  }
}

// ==================== Task Buzzer ====================
void task_buzzer(void* pvParameters) {
  while(1) {
    if(xSemaphoreTake(xBinarySemaphore_Buzzer, portMAX_DELAY) == pdTRUE) {
      digitalWrite(BUZZER, HIGH);
      vTaskDelay(500 / portTICK_PERIOD_MS); // Giảm thời gian hú còi
      digitalWrite(BUZZER, LOW);
    }
  }
}

// ==================== Task Relay ====================
void task_relay(void* pvParameters) {
  while(1) {
    if(xSemaphoreTake(xBinarySemaphore_Relay, portMAX_DELAY) == pdTRUE) {
      digitalWrite(RELAY, LOW); // bật relay (mở khóa)
      vTaskDelay(1000 / portTICK_PERIOD_MS); // Giảm thời gian mở khóa
      digitalWrite(RELAY, HIGH); // tắt relay (khóa lại)
    }
  }
}

// ==================== Các hàm xử lý UID (Không thay đổi) ====================
int find_uid(byte* uid1, int count) {
  for(int i=0;i<count;i++)
    if(memcmp(uid1, table_uid[i], 4)==0) return i;
  return -1;
}

bool add_uid(byte* uid1) {
  if(find_uid(uid1,10)!=-1) return false; // tồn tại
  for(int i=0;i<10;i++) {
    if(memcmp(table_uid[i], empty_uid, 4)==0) {
      memcpy(table_uid[i], uid1, 4);
      return true;
    }
  }
  return false; // full
}

bool delete_uid(byte* uid1) {
  int index = find_uid(uid1,10);
  if(index==-1) return false;
  memset(table_uid[index],0,4);
  return true;
}

String byteArrayToString(byte* uid, int length) {
  String str = "";
  for(int i=0;i<length;i++) {
    if(uid[i]<0x10) str += "0";
    str += String(uid[i], HEX);
    if(i<length-1) str += " ";
  }
  str.toUpperCase(); 
  return str;
}

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  Serial.println("System starting...");

  // Khởi tạo bảng UID: Đảm bảo tất cả các vị trí đều là 0
  for(int i=0; i<10; i++) {
    memset(table_uid[i], 0, 4);
  }
  Serial.println("UID Table initialized (all empty).");

  // Chân input/output
  pinMode(ADD, INPUT_PULLUP);
  pinMode(DELETE, INPUT_PULLUP);
  pinMode(RELAY, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  digitalWrite(RELAY, HIGH); 
  digitalWrite(BUZZER, LOW); 

  // Khởi tạo RFID
  SPI.begin();
  rfid.PCD_Init();
  Serial.println("RFID ready!");

  // Khởi tạo LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();

  // Khởi tạo queue/semaphore
  xQueue_LCD = xQueueCreateStatic(QUEUE_LCD_SIZE,sizeof(RFID_DATA),ucQueueStorage_LCD,&xStaticQueue_LCD);
  xQueue_Button = xQueueCreateStatic(1,sizeof(Mode),ucQueueStorage_Button,&xStaticQueue_Button);
  xBinarySemaphore_Buzzer = xSemaphoreCreateBinary();
  xBinarySemaphore_Relay  = xSemaphoreCreateBinary();
  xBinarySemaphore_LCD_Done = xSemaphoreCreateBinary(); // Semaphore mới

  // Gắn ISR nút nhấn
  attachInterruptArg(digitalPinToInterrupt(ADD), isr_button, (void*)ADD, FALLING);
  attachInterruptArg(digitalPinToInterrupt(DELETE), isr_button, (void*)DELETE, FALLING);

  // Tạo task FreeRTOS
  xTaskCreatePinnedToCore(task_rfid,"Task_RFID",3072,NULL,2,NULL,1); 
  xTaskCreatePinnedToCore(task_lcd,"Task_LCD",2048,NULL,1,NULL,1);
  xTaskCreatePinnedToCore(task_buzzer,"Task_BUZZER",1024,NULL,1,NULL,1);
  xTaskCreatePinnedToCore(task_relay,"Task_RELAY",1024,NULL,1,NULL,1);
}


void loop() {
  vTaskDelete(NULL); // xóa task loop
 /* if(mode == IDLE) {
    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("Moi ban quet the");
  }
  // Xử lý nhấn nút
  if (digitalRead(ADD) == LOW && millis() - delay_add > 500) {
    delay_add = millis();
    Serial.println("Nhấn nút ADD → Hãy quét thẻ để thêm");
    mode = WAIT_ADD;
    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("Dang them the");
    lcd.setCursor(0,1);
    lcd.print("Quet the vao...");
  }

  if (digitalRead(DELETE) == LOW && millis() - delay_delete > 500) {
    delay_delete = millis();
    Serial.println("Nhấn nút DELETE → Hãy quét thẻ để xóa");
    mode = WAIT_DELETE;
    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("Dang xoa the");
    lcd.setCursor(0,1);
    lcd.print("Quet the vao...");
  }

  // đọc UID từ thẻ RFID
  if (!rfid.PICC_IsNewCardPresent()) return; // không có thẻ mới thẻ cũ 
  if (!rfid.PICC_ReadCardSerial()) return; // không đọc được thẻ

  for (int i = 0; i < 4; i++) {
     rfid_data.UID_current[i] = rfid.uid.uidByte[i];
    Serial.print(rfid_data.UID_current[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  // xử lý theo mode
  if (mode == IDLE) {
    Serial.println("Đã đọc thẻ (chỉ lưu UID_current, không thêm/xóa)");
    // check xem thẻ đã có trong bảng chưua có thì mở khóa( mô phỏng thôi)
    if(find_uid(rfid_data.UID_current, 10) != -1) 
    {
      Serial.println("Thẻ hợp lệ, mở khóa!");
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("Mo khoa thanh cong");
      digitalWrite(RELAY, LOW); // mở khóa
      delay(2000); // giữ mở khóa 3s
      digitalWrite(RELAY, HIGH); // khóa lại
    } else {
      Serial.println("Thẻ không hợp lệ, từ chối mở khóa!");
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("The khong hop le");
     digitalWrite(BUZZER, HIGH); // Bật còi báo động
     delay(2000); // giữ còi 2s
    digitalWrite(BUZZER, LOW); // Tắt còi báo động
    }
    delay(2000);// hiển thị 2s
  } 
  else if (mode == WAIT_ADD) 
  {
    if (add_uid(rfid_data.UID_current)) 
    {
      Serial.println("Thêm thành công!");
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("Them thanh cong");
      lcd.setCursor(0,1);
      lcd.print(byteArrayToString(rfid_data.UID_current, 4));
    } else {
      Serial.println("Thẻ đã tồn tại, không thêm!");
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("The da ton tai!");
      lcd.setCursor(0,1);
      lcd.print(byteArrayToString(rfid_data.UID_current, 4));
    }
    delay(2000);// hiển thị 2s
    mode = IDLE; // reset về chờ
  } 
  else if (mode == WAIT_DELETE) 
  {
    if (delete_uid(rfid_data.UID_current)) 
    {
      Serial.println("Xóa thành công!");
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("Xoa thanh cong");
      lcd.setCursor(0,1);
      lcd.print(byteArrayToString(rfid_data.UID_current, 4));
    } else 
    {
      Serial.println("Không tìm thấy thẻ trong danh sách!");
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("Khong thay the");
      lcd.setCursor(0,1);
      lcd.print(byteArrayToString(rfid_data.UID_current, 4));
    }
    delay(2000);// hiển thị 2s
    mode = IDLE; // reset về chờ
  }
  rfid.PICC_HaltA(); // Ngừng giao tiếp với thẻ
  */
}
