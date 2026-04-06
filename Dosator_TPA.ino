#include <ArduinoJson.h>
#include <EEPROM.h>

// Константа для проверки валидности данных в EEPROM (сигнатура)
const uint32_t EEPROM_MAGIC = 0xDEADBEEF;

// Структура для хранения настроек в энергонезависимой памяти
struct Memory {
  uint32_t signature;            // Маркер (если не равен 0xDEADBEEF, память пуста)
  unsigned long w1, w2, w3, wm;  // Рабочие времена для дозаторов 1-3 и мотора
  unsigned long c_time;          // Общее время калибровки (мс)
} settings;

// Класс для управления одним каналом дозирования
class doser {
public:
  int out_pin;                  // Пин реле/выхода
  int control_pin;              // Пин обратной связи
  unsigned long work_time;      // Уставка рабочего времени (мс)
  unsigned long calibr_time;    // Уставка времени калибровки (мс)
  bool on_state;                // Текущий статус (вкл/выкл)
  unsigned long switch_time;    // Время последнего включения
  unsigned long current_timer;  // Активный в данный момент таймер (работа или калибровка)
  bool is_it_motor;             // Флаг: является ли устройство основным мотором
  bool out_error;               // Флаг ошибки (несоответствие входа выходу)
  unsigned long control_time;   // Таймер для периодической проверки обратной связи

  void start(bool calibr);  // Запуск (true - калибровка, false - обычный цикл)
  void stop();              // Принудительная остановка
  void check();             // Ежесекундная проверка состояния и ошибок

  // Возвращает остаток времени работы в мс
  unsigned long get_rem() {
    if (!on_state) return 0;
    unsigned long passed = millis() - switch_time;
    return (passed >= current_timer) ? 0 : (current_timer - passed);
  }
};

// Запуск дозатора
void doser::start(bool calibr) {
  if (calibr) {
    on_state = true;
    current_timer = calibr_time;
    digitalWrite(out_pin, HIGH);
    switch_time = control_time = millis();
  } else if (work_time != 0) {
    on_state = true;
    current_timer = work_time;
    digitalWrite(out_pin, HIGH);
    switch_time = control_time = millis();
  }
}

// Остановка дозатора
void doser::stop() {
  if (on_state) {
    digitalWrite(out_pin, LOW);
    on_state = false;
    switch_time = control_time = millis();
  }
}

// Проверка состояния: автовыключение по таймеру и контроль ошибок
void doser::check() {
  // 1. Проверка завершения времени работы
  if (on_state && ((millis() - switch_time) >= current_timer)) stop();

  // 2. Проверка обратной связи каждые 200 мс
  if ((millis() - control_time) > 200) {
    bool signal1 = !digitalRead(control_pin);  // Инверсия (PULLUP)
    if (is_it_motor) {
      // Для мотора проверяем 3 пина подряд
      bool signal2 = !digitalRead(control_pin + 1);
      bool signal3 = !digitalRead(control_pin + 2);
      out_error = !(signal1 == on_state && signal2 == on_state && signal3 == on_state);
    } else {
      // Для обычного дозатора проверяем 1 пин
      out_error = !(signal1 == on_state);
    }
    control_time = millis();
  }
}

// Пины и объекты
const int inj_pin = 12;  // Пин внешнего сигнала впрыска
doser dos1{ 2, 6, 0, 100000, false, 0, 0, false, false, 0 },
  dos2{ 3, 7, 0, 100000, false, 0, 0, false, false, 0 },
  dos3{ 4, 8, 0, 100000, false, 0, 0, false, false, 0 },
  motor{ 5, 9, 0, 100000, false, 0, 0, true, false, 0 };

unsigned short exc_timer = 100;  // Интервал обмена с Raspberry (мс)
unsigned long last_excTime;

// Основная функция обмена данными по JSON
void serial_exchange() {
  if (Serial.available()) {
    StaticJsonDocument<400> doc;
    DeserializationError error = deserializeJson(doc, Serial);
    if (error) return;

    bool should_save = false;  // Флаг необходимости записи в EEPROM

    // 1. Установка рабочих времен
    if (doc.containsKey("id") && doc.containsKey("work_time")) {
      int id = doc["id"];
      unsigned long time = doc["work_time"];
      if (id == 0 && settings.w1 != time) {
        settings.w1 = dos1.work_time = time;
        should_save = true;
      } else if (id == 1 && settings.w2 != time) {
        settings.w2 = dos2.work_time = time;
        should_save = true;
      } else if (id == 2 && settings.w3 != time) {
        settings.w3 = dos3.work_time = time;
        should_save = true;
      } else if (id == 3 && settings.wm != time) {
        settings.wm = motor.work_time = time;
        should_save = true;
      }
    }

    // 2. Установка времени калибровки (в секундах)
    if (doc.containsKey("calibr_time")) {
      unsigned long c_time = (unsigned long)doc["calibr_time"] * 1000;
      if (settings.c_time != c_time) {
        settings.c_time = c_time;
        dos1.calibr_time = dos2.calibr_time = dos3.calibr_time = c_time;
        should_save = true;
      }
    }

    // БЕРЕЖНАЯ ЗАПИСЬ В EEPROM: Сравниваем данные перед записью
    if (should_save) {
      Memory currentStored;
      EEPROM.get(0, currentStored);
      // Если структура в памяти отличается от новой - записываем
      if (memcmp(&currentStored, &settings, sizeof(Memory)) != 0) {
        EEPROM.put(0, settings);
      }
    }

    // 3. Управление калибровкой (старт/стоп)
    if (doc.containsKey("id") && doc.containsKey("calibr_on")) {
      int id = doc["id"];
      bool c_on = (doc["calibr_on"] == 1);
      if (id == 0) c_on ? dos1.start(true) : dos1.stop();
      if (id == 1) c_on ? dos2.start(true) : dos2.stop();
      if (id == 2) c_on ? dos3.start(true) : dos3.stop();
    }

    // 4. Программная имитация впрыска (тест)
    if (doc.containsKey("test_start") && doc["test_start"] == 1) {
      if (!motor.on_state && !dos1.on_state && !dos2.on_state && !dos3.on_state) {
        dos1.start(false);
        dos2.start(false);
        dos3.start(false);
        motor.start(false);
      }
    }

    // 5. Отправка текущих настроек по запросу get_param
    if (doc.containsKey("get_param")) {
      StaticJsonDocument<256> res;
      res["w1"] = settings.w1;
      res["w2"] = settings.w2;
      res["w3"] = settings.w3;
      res["wm"] = settings.wm;
      res["calibr_t"] = settings.c_time / 1000;
      serializeJson(res, Serial);
      Serial.println();
    }

    // 6. Отправка состояния и ошибок по запросу get_state
    if (doc.containsKey("get_state")) {
      StaticJsonDocument<400> response;
      if (dos1.out_error || dos2.out_error || dos3.out_error || motor.out_error) response["err"] = true;
      if (dos1.out_error) response["d1_e"] = true;
      if (dos2.out_error) response["d2_e"] = true;
      if (dos3.out_error) response["d3_e"] = true;
      if (motor.out_error) response["m_e"] = true;
      response["d1_r"] = dos1.get_rem();
      response["d2_r"] = dos2.get_rem();
      response["d3_r"] = dos3.get_rem();
      response["m_r"] = motor.get_rem();
      serializeJson(response, Serial);
      Serial.println();
    }
  }
}

void setup() {
  Serial.begin(115200);

  // Инициализация EEPROM
  EEPROM.get(0, settings);
  if (settings.signature != EEPROM_MAGIC) {
    // Если подпись не совпала, забиваем нулями
    settings.signature = EEPROM_MAGIC;
    settings.w1 = settings.w2 = settings.w3 = settings.wm = 0;
    settings.c_time = 100000;  // 100 сек по дефолту
    EEPROM.put(0, settings);
  }

  // Применяем загруженные настройки к объектам
  dos1.work_time = settings.w1;
  dos2.work_time = settings.w2;
  dos3.work_time = settings.w3;
  motor.work_time = settings.wm;
  dos1.calibr_time = dos2.calibr_time = dos3.calibr_time = settings.c_time;

  // Настройка пинов
  pinMode(dos1.out_pin, OUTPUT);
  pinMode(dos2.out_pin, OUTPUT);
  pinMode(dos3.out_pin, OUTPUT);
  pinMode(motor.out_pin, OUTPUT);
  pinMode(dos1.control_pin, INPUT_PULLUP);
  pinMode(dos2.control_pin, INPUT_PULLUP);
  pinMode(dos3.control_pin, INPUT_PULLUP);
  pinMode(motor.control_pin, INPUT_PULLUP);
  pinMode(motor.control_pin + 1, INPUT_PULLUP);
  pinMode(motor.control_pin + 2, INPUT_PULLUP);
  pinMode(inj_pin, INPUT_PULLUP);

  last_excTime = millis();
}

void loop() {
  // Обмен с Raspberry Pi по таймеру
  if (millis() - last_excTime >= exc_timer) {
    serial_exchange();
    last_excTime = millis();
  }

  // Проверка логики работы всех дозаторов
  dos1.check();
  dos2.check();
  dos3.check();
  motor.check();

  // Логика физического входа (сигнал впрыска)
  static unsigned long inj_filter = 0;
  static bool inj_processed = false;
  bool signal = !digitalRead(inj_pin);

  if (signal) {
    if (inj_filter == 0) inj_filter = millis();
    // Антидребезг 50 мс
    if ((millis() - inj_filter > 50) && !inj_processed) {
      // Запуск, только если всё выключено
      if (!motor.on_state && !dos1.on_state && !dos2.on_state && !dos3.on_state) {
        dos1.start(false);
        dos2.start(false);
        dos3.start(false);
        motor.start(false);
        inj_processed = true;
      }
    }
  } else {
    inj_filter = 0;
    inj_processed = false;
  }
}
