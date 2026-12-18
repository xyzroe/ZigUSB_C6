#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/temperature_sensor.h"
#include "iot_button.h"
#include "button_gpio.h"
#include "ina219.h"
#include "string.h"
#include "esp_timer.h"

#include "main.h"
#include "const.h"
#include "perf.h"
#include "tools.h"
#include "zigbee.h"

/* Last USB state written to NVS; -1 = unknown */
static int usb_persisted_state = -1;
/* Set while the boot-time power-on rule result is not yet persisted */
static bool usb_boot_persist_pending = false;
/* Set while init_outputs() applies the power-on rule */
static bool usb_applying_boot_rule = false;

/* Persist the USB state only if it differs from what is in NVS */
static void usb_persist_state(bool state)
{
    if (usb_persisted_state != (int)state && write_NVS("USB_state", state))
    {
        usb_persisted_state = state;
    }
}

/* Power stayed up long enough after boot: commit the boot-rule state */
static void usb_boot_persist_cb(void *arg)
{
    if (usb_boot_persist_pending)
    {
        usb_boot_persist_pending = false;
        usb_persist_state(data.USB_state);
    }
}

void init_outputs()
{
    ESP_LOGI(__func__, "setup LEDs gpios");
    gpio_reset_pin(EXT_LED_GPIO);
    gpio_set_direction(EXT_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_pulldown_en(EXT_LED_GPIO);
    gpio_set_level(EXT_LED_GPIO, LED_OFF_STATE);

    gpio_reset_pin(INT_LED_GPIO);
    gpio_set_direction(INT_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_pulldown_en(INT_LED_GPIO);
    gpio_set_level(INT_LED_GPIO, LED_OFF_STATE);

    ESP_LOGI(__func__, "setup USB gpio");
    gpio_reset_pin(USB_GPIO);
    gpio_set_direction(USB_GPIO, GPIO_MODE_OUTPUT);
    gpio_pullup_en(USB_GPIO);
    /* data.USB_state holds the state persisted before power loss */
    usb_persisted_state = data.USB_state;
    /* The state applied by the power-on rule is persisted only after
       power has been stable for USB_BOOT_PERSIST_DELAY_US. A plug-in bounce
       (several resets in a row) would otherwise toggle twice. */
    usb_applying_boot_rule = true;
    switch (data.start_up_on_off)
    {
    case 0:
        usb_driver_set_power(0);
        break;
    case 1:
        usb_driver_set_power(1);
        break;
    case 2:
        usb_driver_set_power(!data.USB_state);
        break;
    case 255:
        usb_driver_set_power(data.USB_state);
        break;
    default:
        break;
    }
    usb_applying_boot_rule = false;
    usb_boot_persist_pending = true;
    const esp_timer_create_args_t args = {.callback = usb_boot_persist_cb, .name = "usb_persist"};
    esp_timer_handle_t timer = NULL;
    if (esp_timer_create(&args, &timer) != ESP_OK || esp_timer_start_once(timer, USB_BOOT_PERSIST_DELAY_US) != ESP_OK)
    {
        usb_boot_persist_cb(NULL); /* fall back to an immediate write */
    }
}

/*(void init_pullup_i2c_pins()
{
    ESP_LOGI(__func__, "setup I2C_SDA_GPIO");
    gpio_reset_pin(I2C_SDA_GPIO);
    gpio_pullup_en(I2C_SDA_GPIO);
    ESP_LOGI(__func__, "setup I2C_SCL_GPIO");
    gpio_reset_pin(I2C_SCL_GPIO);
    gpio_pullup_en(I2C_SCL_GPIO);
}*/

void usb_driver_set_power(bool state)
{
    gpio_set_level(USB_GPIO, state);
    ext_led_action(state);
    ESP_LOGI(__func__, "Setting USB power to %d", state);
    data.USB_state = state;
    /* Always track the actual output state (command, button or boot rule),
       so "previous" and "toggle" work after any power cycle.
       Write only on change to spare the flash. */
    if (!usb_applying_boot_rule)
    {
        /* command or button: persist now, the deferred boot write is obsolete */
        usb_boot_persist_pending = false;
        usb_persist_state(state);
    }
}

void led_task(void *pvParameters)
{
    ESP_LOGI(__func__, "starting");
    // led_hz = 1;
    while (1)
    {
        if (led_hz > 0)
        {
            int_led_blink();
            vTaskDelay(pdMS_TO_TICKS(1000 / led_hz));
        }
        else
        {
            // LED disabled

            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void int_led_blink()
{
    if (data.int_led_mode)
    {
        gpio_set_level(INT_LED_GPIO, LED_ON_STATE);
        vTaskDelay(pdMS_TO_TICKS(150));
        gpio_set_level(INT_LED_GPIO, LED_OFF_STATE);
    }
}

void ext_led_action(int mode)
{
    // ESP_LOGW(__func__, "ext_led_action: mode %d, ex_led_m: %d", mode, data.ext_led_mode);
    if (data.ext_led_mode)
    {
        if (mode == 1)
        {
            // ESP_LOGW(__func__, "ext_led_action: LED ON");
            gpio_set_level(EXT_LED_GPIO, 0);
        }
        else if (mode == 0)
        {
            // ESP_LOGW(__func__, "ext_led_action: LED OFF");
            gpio_set_level(EXT_LED_GPIO, 1);
        }
        else if (mode == 1)
        {
            // ESP_LOGW(__func__, "ext_led_action: LED invert");
            int level = gpio_get_level(EXT_LED_GPIO);
            gpio_set_level(EXT_LED_GPIO, !level);
        }
        else if (mode == 2)
        {
            // ESP_LOGW(__func__, "ext_led_action: LED blink");
            int level = gpio_get_level(EXT_LED_GPIO);
            gpio_set_level(EXT_LED_GPIO, !level);
            vTaskDelay(pdMS_TO_TICKS(250));
            gpio_set_level(EXT_LED_GPIO, level);
        }
    }
}

void register_alarm_input()
{
    const button_config_t gpio_alarm_cfg = {0};
    const button_gpio_config_t gpio_alarm_gpio_cfg = {
        .gpio_num = ALARM_GPIO,
        .active_level = 0,
    };

    button_handle_t gpio_alarm = NULL;
    if (iot_button_new_gpio_device(&gpio_alarm_cfg, &gpio_alarm_gpio_cfg, &gpio_alarm) != ESP_OK || gpio_alarm == NULL)
    {
        ESP_LOGE(__func__, "Alarm input create failed");
        return;
    }

    iot_button_register_cb(gpio_alarm, BUTTON_PRESS_UP, NULL, alarm_input_deactive_cb, NULL);
    iot_button_register_cb(gpio_alarm, BUTTON_PRESS_DOWN, NULL, alarm_input_active_cb, NULL);
}

static void alarm_input_active_cb(void *arg, void *usr_data)
{
    ESP_LOGE(__func__, "active");
    data.alarm_state = 1;
    send_alarm_state(data.alarm_state);
}

static void alarm_input_deactive_cb(void *arg, void *usr_data)
{
    ESP_LOGE(__func__, "deactive");
    data.alarm_state = 0;
    send_alarm_state(data.alarm_state);
}

void register_button(int pin)
{
    const button_config_t gpio_btn_cfg = {
        .long_press_time = LONG_PRESS_TIME,
        .short_press_time = SHORT_PRESS_TIME,
    };
    const button_gpio_config_t gpio_btn_gpio_cfg = {
        .gpio_num = pin,
        .active_level = 0,
    };

    button_handle_t gpio_btn = NULL;
    if (iot_button_new_gpio_device(&gpio_btn_cfg, &gpio_btn_gpio_cfg, &gpio_btn) != ESP_OK || gpio_btn == NULL)
    {
        ESP_LOGE(__func__, "Button on pin %d create failed", pin);
        return;
    }

    iot_button_register_cb(gpio_btn, BUTTON_SINGLE_CLICK, NULL, button_single_click_cb, NULL);
    iot_button_register_cb(gpio_btn, BUTTON_LONG_PRESS_START, NULL, button_long_press_cb, NULL);
    ESP_LOGI(__func__, "Button on pin %d registered", pin);
}

static void button_single_click_cb(void *arg, void *usr_data)
{
    ESP_LOGI(__func__, "single click");
    bool new_state = !(data.USB_state);

    usb_driver_set_power(new_state);
    send_bin_cfg_option(SENSOR_ENDPOINT, new_state);
}

static void button_long_press_cb(void *arg, void *usr_data)
{
    ESP_LOGI(__func__, "long press - leave & reset");
    data.ext_led_mode = 1; // Force turn LED ON
    for (int i = 0; i < 5; i++)
    {
        ext_led_action(3);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    esp_zb_bdb_reset_via_local_action();
    esp_zb_factory_reset();
}

void int_temp_task(void *pvParameters)
{
    ESP_LOGI(__func__, "initializing temperature sensor");
    temperature_sensor_handle_t temp_handle = NULL;
    temperature_sensor_config_t temp_sensor_config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 60);
    ESP_ERROR_CHECK(temperature_sensor_install(&temp_sensor_config, &temp_handle));

    // ESP_LOGI(__func__, "enable temperature sensor");
    // ESP_ERROR_CHECK(temperature_sensor_enable(temp_handle));

    ESP_LOGI(__func__, "starting the loop");
    while (1)
    {
        // Enable temperature sensor
        ESP_ERROR_CHECK(temperature_sensor_enable(temp_handle));

        // Get converted sensor data
        float tsens_out;
        uint16_t new_CPU_temp;
        ESP_ERROR_CHECK(temperature_sensor_get_celsius(temp_handle, &tsens_out));
        // printf("Temperature in %f °C\n", tsens_out);

        // Disable the temperature sensor if it is not needed and save the power
        ESP_ERROR_CHECK(temperature_sensor_disable(temp_handle));

        new_CPU_temp = (float)(tsens_out * 100);

        if (new_CPU_temp != CPU_temp)
        {
            CPU_temp = new_CPU_temp;
            update_attributes(ATTRIBUTE_TEMP);
        }

        vTaskDelay(pdMS_TO_TICKS(CPU_TEMP_INTERVAL));

#ifdef TEST_MODE
        get_rtc_time();
        ESP_LOGI(__func__, "time %s", strftime_buf);
#endif
    }
}

void ina219_task(void *pvParameters)
{
    ina219_t dev;
    memset(&dev, 0, sizeof(ina219_t));

    assert(SHUNT_RESISTOR_MILLI_OHM > 0);
    ESP_ERROR_CHECK(ina219_init_desc(&dev, I2C_ADDR, I2C_PORT, I2C_SDA_GPIO, I2C_SCL_GPIO));
    ESP_LOGI(__func__, "initializing");
    ESP_ERROR_CHECK(ina219_init(&dev));

    ESP_LOGI(__func__, "configuring");
    ESP_ERROR_CHECK(ina219_configure(&dev, INA219_BUS_RANGE_16V, INA219_GAIN_0_125,
                                     INA219_RES_12BIT_1S, INA219_RES_12BIT_1S, INA219_MODE_CONT_SHUNT_BUS));

    ESP_LOGI(__func__, "calibrating");

    ESP_ERROR_CHECK(ina219_calibrate(&dev, (float)SHUNT_RESISTOR_MILLI_OHM / 1000.0f));

    ESP_LOGI(__func__, "starting the loop");
    while (1)
    {
        ESP_ERROR_CHECK(ina219_get_bus_voltage(&dev, &ina_bus_voltage));
        ESP_ERROR_CHECK(ina219_get_shunt_voltage(&dev, &ina_shunt_voltage));
        ESP_ERROR_CHECK(ina219_get_current(&dev, &ina_current));
        ESP_ERROR_CHECK(ina219_get_power(&dev, &ina_power));

        ESP_LOGW(__func__, "VBUS: %.04f V, IBUS: %.04f A, PBUS: %.04f W",
                 ina_bus_voltage, ina_current, ina_power);

        uint16_t new_voltage, new_current, new_power;
        // ZCL must be V,A,W = uint16. But we need more accuaracy - so use *100.
        new_voltage = (float)(ina_bus_voltage * 100);
        new_current = (float)(ina_current * 100);
        new_power = (float)(ina_power * 100);

        // Check if values have changed
        if (new_voltage != voltage || new_current != current || new_power != power)
        {
            // Update global variables
            voltage = new_voltage;
            current = new_current;
            power = new_power;

            // Send update attribute
            update_attributes(ATTRIBUTE_ELECTRO);
        }

        vTaskDelay(pdMS_TO_TICKS(INA219_INTERVAL));
    }
}

void test_task(void *pvParameters)
{

    ESP_LOGI(__func__, "starting test task");
    while (1)
    {
        float ina_bus_voltage = round_to_4_decimals(random_float(4.5, 5.5));
        float ina_current = round_to_4_decimals(random_float(0.0, 2.0));
        float ina_power = round_to_4_decimals(ina_bus_voltage * ina_current);

        ESP_LOGW(__func__, "VBUS: %.04f V, IBUS: %.04f A, PBUS: %.04f W",
                 ina_bus_voltage, ina_current, ina_power);

        // ZCL must be V,A,W = uint16. But we need more accuaracy - so use *100.
        voltage = (float)(ina_bus_voltage * 100);
        current = (float)(ina_current * 100);
        power = (float)(ina_power * 100);

        update_attributes(ATTRIBUTE_ELECTRO);

        vTaskDelay(pdMS_TO_TICKS(INA219_INTERVAL));
    }
}
