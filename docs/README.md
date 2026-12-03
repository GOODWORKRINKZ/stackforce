# Документация StackForce

> Полная документация для четырехногого колесного робота StackForce

## 📚 Навигация по документации

### 🚀 Быстрый старт

- **[QUICKSTART.md](QUICKSTART.md)** - Быстрое руководство по запуску робота
- **[OVERVIEW.md](OVERVIEW.md)** - Общий обзор проекта и архитектуры
- **[HARDWARE.md](HARDWARE.md)** - Описание аппаратного обеспечения
- **[CODE_REVIEW.md](CODE_REVIEW.md)** - Код-ревью прошивки: найденные проблемы и что проверить на роботе

### ⚙️ Калибровка

- **[CALIBRATION.md](CALIBRATION.md)** - Полное руководство по калибровке
- **[CALIBRATION_QUICK.md](CALIBRATION_QUICK.md)** - Краткая инструкция по калибровке
- **[CALIBRATION_STEP1_FR.md](CALIBRATION_STEP1_FR.md)** - Калибровка передней правой ноги (пример)
- **[CALIBRATION_RESULTS.md](CALIBRATION_RESULTS.md)** - Результаты калибровки
- **[SERVO_CALIBRATION.md](SERVO_CALIBRATION.md)** - Калибровка сервоприводов
- **[IK_CALIBRATION.md](IK_CALIBRATION.md)** - Калибровка обратной кинематики
- **[README_CALIBRATION.md](README_CALIBRATION.md)** - Дополнительная информация по калибровке

### 🦿 Кинематика и походка

- **[GAIT_QUICKSTART.md](GAIT_QUICKSTART.md)** - Быстрый старт с системой походок
- **[GAIT_SYSTEM.md](GAIT_SYSTEM.md)** - Описание системы походок
- **[GAIT_THEORY.md](GAIT_THEORY.md)** - Теория походок
- **[GAIT_SELECTION.md](GAIT_SELECTION.md)** - Выбор походки
- **[HEIGHT_EXPLANATION.md](HEIGHT_EXPLANATION.md)** - Объяснение управления высотой

### 🔧 Настройка и конфигурация

- **[SERVO_MAPPING.md](SERVO_MAPPING.md)** - Маппинг сервоприводов
- **[LEG_REMAPPING.md](LEG_REMAPPING.md)** - Переназначение ног
- **[RC_CHANNEL_MAPPING.md](RC_CHANNEL_MAPPING.md)** - Маппинг каналов радиоуправления
- **[FIX_INITIAL_POSITION.md](FIX_INITIAL_POSITION.md)** - Исправление начальной позиции

### 📡 Управление и связь

- **[PPM_vs_SBUS.md](PPM_vs_SBUS.md)** - Сравнение PPM и SBUS протоколов
- **[BUZZER_SOUNDS.md](BUZZER_SOUNDS.md)** - Звуковые сигналы зуммера

### 🎛️ Алгоритмы управления

- **[PID_CONTROLLER.md](PID_CONTROLLER.md)** - ПИД регуляторы
- **[STABILIZATION_THEORY.md](STABILIZATION_THEORY.md)** - Теория стабилизации

### 📦 Библиотеки и разработка

- **[LIBRARIES.md](LIBRARIES.md)** - Используемые библиотеки
- **[REFACTORING_README.md](REFACTORING_README.md)** - Информация о рефакторинге кода
- **[CHANGELOG.md](CHANGELOG.md)** - История изменений

### 📄 Дополнительные материалы

- **[SN65HVD230.PDF](SN65HVD230.PDF)** - Документация на CAN трансивер

---

## 🗂️ Структура документации

### Для новичков
1. Начните с [QUICKSTART.md](QUICKSTART.md)
2. Изучите [HARDWARE.md](HARDWARE.md)
3. Выполните [CALIBRATION.md](CALIBRATION.md)
4. Прочитайте [GAIT_QUICKSTART.md](GAIT_QUICKSTART.md)

### Для продвинутых пользователей
- Изучите теорию в [GAIT_THEORY.md](GAIT_THEORY.md) и [STABILIZATION_THEORY.md](STABILIZATION_THEORY.md)
- Настройте систему используя [PID_CONTROLLER.md](PID_CONTROLLER.md)
- Работайте с кодом согласно [REFACTORING_README.md](REFACTORING_README.md)

### Для разработчиков
- Ознакомьтесь с [LIBRARIES.md](LIBRARIES.md)
- Следите за изменениями в [CHANGELOG.md](CHANGELOG.md)
- Изучите внутреннюю структуру в [GAIT_SYSTEM.md](GAIT_SYSTEM.md)

---

## 📞 Поддержка

Если у вас возникли вопросы или проблемы, проверьте соответствующие разделы документации. Для технических вопросов обращайтесь к разделу TROUBLESHOOTING в основном README.md проекта.
