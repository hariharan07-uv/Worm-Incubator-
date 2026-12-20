# 🪱 ESP32 Smart Worm Incubation System – v19

An ESP32-based automated worm incubation and environmental monitoring system designed to monitor and regulate incubation conditions.

The system uses a **BME280 environmental sensor** to continuously measure temperature, humidity and atmospheric pressure. Based on configurable thresholds, the ESP32 automatically controls the heater and humidifier through an MCP23017 I/O expander.

A DS3231 Real-Time Clock manages the lighting schedule, while an LCD interface and physical buttons allow users to monitor live environmental conditions and configure system parameters.

The AT24C64 EEPROM provides persistent storage for user-defined incubation settings, ensuring configurations are retained after power cycles.

## Key Features

- 🪱 Automated worm incubation environment management.
- 🌡️ BME280-based temperature monitoring.
- 💧 Real-time humidity monitoring.
- 🌬️ Atmospheric pressure measurement.
- 🔥 Automatic heater control.
- 💦 Automatic humidifier control.
- 💡 RTC-based automatic lighting schedule.
- 🕒 DS3231 date and time management.
- 💾 AT24C64 EEPROM settings persistence.
- 🖥️ 20×4 LCD monitoring interface.
- 🎛️ Physical button-based configuration.
- 🚨 Temperature and humidity fault indication.
- 🛡️ Sensor-validity-based relay safety.

**Firmware:** v19  
**Controller:** ESP32  
**Sensor:** BME280  
**RTC:** DS3231  
**I/O Expander:** MCP23017
