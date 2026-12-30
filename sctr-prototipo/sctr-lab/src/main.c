/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Detector de caidas para Raspberry Pi Pico (RP2040) + LIS3DH por I2C.
 *
 * - GP17: zumbador (activo en alto). Se pone a 0 lo primero al arrancar y
 *   solo suena en rafagas cortas de 50-100 ms, nunca en continuo.
 * - GP16: pulsador a GND con pull-up interno (activo en bajo), con
 *   interrupcion + antirrebote de 20 ms (k_work_delayable).
 * - GP25: LED interno de la Pico.
 * - LIS3DH en I2C0 (GP4/GP5), direccion 0x18, sin INT1/INT2: sondeo a
 *   100 Hz disparado por k_timer (sin k_sleep acumulativo).
 *
 * FSM: REPOSO -> CAIDA_LIBRE -> PRE_ALARMA (10 s) -> ALARMA.
 * Cancelacion en PRE_ALARMA/ALARMA: 1 pulsacion confirmada del pulsador.
 */

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

/* Umbrales y tiempos (configurables recompilando) */
#define SAMPLE_PERIOD_MS    10      /* 100 Hz */
#define FREE_FALL_MAX_G     0.5f    /* por debajo: caida libre */
#define IMPACT_MIN_G        3.0f    /* pico de impacto (rango 2.5-3.0 g) */
#define FREE_FALL_WINDOW_MS 500     /* impacto valido tras la caida libre */
#define PRE_ALARM_WINDOW_MS 10000   /* ventana para cancelar la pre-alarma */
#define DEBOUNCE_MS         20
#define STANDARD_GRAVITY    9.80665f

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec zumbador =
	GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, zumbador_gpios);
static const struct gpio_dt_spec pulsador =
	GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, pulsador_gpios);
static const struct gpio_dt_spec led_interno =
	GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static const struct device *const sensor =
	DEVICE_DT_GET(DT_NODELABEL(lis3dh));

enum estado_fsm {
	ESTADO_REPOSO = 0,
	ESTADO_CAIDA_LIBRE,
	ESTADO_PRE_ALARMA,
	ESTADO_ALARMA,
};

static enum estado_fsm estado_actual = ESTADO_REPOSO;
static int64_t estado_desde_ms;
static bool zumbador_nivel;               /* false = GP17 a 0 (silencio) */
static bool led_nivel;
static volatile bool pulsador_pendiente;  /* puesto por el work de antirrebote */
static bool pulsador_confirmado;          /* solo lo toca el work handler */

static struct gpio_callback pulsador_cb;
static struct k_timer muestra_timer;
K_SEM_DEFINE(muestras_sem, 0, 1);          /* limite 1: no acumula muestras */

static const char *estado_nombre(enum estado_fsm estado)
{
	switch (estado) {
	case ESTADO_CAIDA_LIBRE:
		return "CAIDA_LIBRE";
	case ESTADO_PRE_ALARMA:
		return "PRE_ALARMA";
	case ESTADO_ALARMA:
		return "ALARMA";
	case ESTADO_REPOSO:
	default:
		return "REPOSO";
	}
}

static void cambiar_estado(enum estado_fsm nuevo, int64_t ahora_ms)
{
	if (nuevo == estado_actual) {
		return;
	}
	estado_actual = nuevo;
	estado_desde_ms = ahora_ms;
	printk("[INFO] Estado: %s\r\n", estado_nombre(nuevo));
}

/* Ráfagas cortas, nunca continuo (zumbador sin transistor). */
static void actualizar_salidas(int64_t ahora_ms)
{
	bool zumbador_on = false;
	bool led_on = false;
	int64_t t = ahora_ms - estado_desde_ms;

	switch (estado_actual) {
	case ESTADO_PRE_ALARMA:
		zumbador_on = (t % 1000) < 100;        /* 100 ms ON / 900 ms OFF */
		led_on = ((t % 1000) < 500);           /* parpadeo */
		break;
	case ESTADO_ALARMA:
		/* 3 x (100 ms ON / 100 ms OFF) + 500 ms OFF */
		zumbador_on = (t % 1000) < 100 ||
			      ((t % 1000) >= 200 && (t % 1000) < 300) ||
			      ((t % 1000) >= 400 && (t % 1000) < 500);
		led_on = true;
		break;
	case ESTADO_CAIDA_LIBRE:
		led_on = true;
		break;
	case ESTADO_REPOSO:
	default:
		break;
	}

	if (zumbador_on != zumbador_nivel) {
		gpio_pin_set_dt(&zumbador, zumbador_on ? 1 : 0);
		zumbador_nivel = zumbador_on;
	}
	if (led_on != led_nivel) {
		gpio_pin_set_dt(&led_interno, led_on ? 1 : 0);
		led_nivel = led_on;
	}
}

static void procesar_pulsador(int64_t ahora_ms)
{
	if (!pulsador_pendiente) {
		return;
	}
	pulsador_pendiente = false;
	if (estado_actual == ESTADO_PRE_ALARMA ||
	    estado_actual == ESTADO_ALARMA) {
		printk("[INFO] Pulsador: alarma cancelada, rearme a REPOSO\r\n");
		cambiar_estado(ESTADO_REPOSO, ahora_ms);
	}
}

static void actualizar_fsm(float mag_g, int64_t ahora_ms)
{
	switch (estado_actual) {
	case ESTADO_REPOSO:
		if (mag_g < FREE_FALL_MAX_G) {
			cambiar_estado(ESTADO_CAIDA_LIBRE, ahora_ms);
		}
		break;
	case ESTADO_CAIDA_LIBRE:
		if (mag_g > IMPACT_MIN_G) {
			printk("[INFO] Impacto pico=%.2f g\r\n", (double)mag_g);
			cambiar_estado(ESTADO_PRE_ALARMA, ahora_ms);
		}
		break;
	default:
		break;
	}
}

static void comprobar_timeouts(int64_t ahora_ms)
{
	if (estado_actual == ESTADO_CAIDA_LIBRE &&
	    (ahora_ms - estado_desde_ms) >= FREE_FALL_WINDOW_MS) {
		cambiar_estado(ESTADO_REPOSO, ahora_ms);
	} else if (estado_actual == ESTADO_PRE_ALARMA &&
		   (ahora_ms - estado_desde_ms) >= PRE_ALARM_WINDOW_MS) {
		printk("[AVISO] Sin cancelacion en 10 s: ALARMA\r\n");
		cambiar_estado(ESTADO_ALARMA, ahora_ms);
	}
}

/* Handler del k_timer: solo despierta al bucle (contexto ISR, sin I2C). */
static void muestra_timer_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_sem_give(&muestras_sem);
}

/* 20 ms despues del ultimo flanco: solo vale el nivel ya estable. */
static void debounce_handler(struct k_work *work)
{
	int nivel;

	ARG_UNUSED(work);
	nivel = gpio_pin_get_dt(&pulsador);
	if (nivel > 0) {                  /* activo (GND, por GPIO_ACTIVE_LOW) */
		if (!pulsador_confirmado) {
			pulsador_confirmado = true;
			pulsador_pendiente = true;
		}
	} else if (nivel == 0) {         /* soltado: rearma la deteccion */
		pulsador_confirmado = false;
	}
}

K_WORK_DELAYABLE_DEFINE(debounce_work, debounce_handler);

/* ISR del pulsador: solo reprograma el antirrebote, sin I2C ni bloqueos. */
static void pulsador_isr(const struct device *dev,
			 struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	k_work_reschedule(&debounce_work, K_MSEC(DEBOUNCE_MS));
}

static float valor_a_g(const struct sensor_value *v)
{
	return ((float)v->val1 + (float)v->val2 * 1e-6f) / STANDARD_GRAVITY;
}

int main(void)
{
	int rc;
	int fallos_i2c_consecutivos = 0;
	int64_t ultimo_log_ms = 0;

	/* 1) GP17 (zumbador) a 0 lo primero, antes que sensor y consola. */
	rc = gpio_pin_configure_dt(&zumbador, GPIO_OUTPUT_INACTIVE);
	if (rc != 0) {
		printk("[ERR] No se pudo dejar el zumbador (GP17) a 0: %d\r\n", rc);
		return 0;
	}
	zumbador_nivel = false;

	/* 2) LED interno GP25 apagado y pulsador GP16 con pull-up (activo bajo).
	 *    Los flags del DT (GPIO_PULL_UP | GPIO_ACTIVE_LOW) ya los incluye
	 *    gpio_pin_configure_dt() a traves de dt_flags.
	 */
	rc = gpio_pin_configure_dt(&led_interno, GPIO_OUTPUT_INACTIVE);
	if (rc != 0) {
		printk("[ERR] LED interno (GP25) no listo: %d\r\n", rc);
		return 0;
	}
	rc = gpio_pin_configure_dt(&pulsador, GPIO_INPUT);
	if (rc != 0) {
		printk("[ERR] Pulsador (GP16) no listo: %d\r\n", rc);
		return 0;
	}
	gpio_init_callback(&pulsador_cb, pulsador_isr, BIT(pulsador.pin));
	rc = gpio_add_callback(pulsador.port, &pulsador_cb);
	if (rc != 0) {
		printk("[ERR] No se pudo registrar el pulsador: %d\r\n", rc);
		return 0;
	}
	rc = gpio_pin_interrupt_configure_dt(&pulsador, GPIO_INT_EDGE_BOTH);
	if (rc != 0) {
		printk("[ERR] Interrupcion del pulsador no lista: %d\r\n", rc);
		return 0;
	}

	/* 3) LIS3DH por I2C0 (0x18). Sin INT1/INT2: sondeo. */
	if (!device_is_ready(sensor)) {
		printk("[ERR] LIS3DH (lis3dh@18) no listo: revisar cableado/alimentacion\r\n");
		return 0;
	}

	printk("[INFO] Detector de caidas Pico+LIS3DH: arranque correcto\r\n");
	printk("[INFO] Muestreo 100 Hz, rango +-8 g, ODR 100 Hz (Kconfig)\r\n");
	estado_desde_ms = k_uptime_get();
	printk("[INFO] Estado: %s\r\n", estado_nombre(estado_actual));

	/* 4) Timer periodico de 10 ms: marca el ritmo sin sleep acumulativo. */
	k_timer_init(&muestra_timer, muestra_timer_expiry, NULL);
	k_timer_start(&muestra_timer, K_MSEC(SAMPLE_PERIOD_MS),
		      K_MSEC(SAMPLE_PERIOD_MS));

	while (true) {
		struct sensor_value accel[3];
		int64_t ahora_ms;
		int ret;

		k_sem_take(&muestras_sem, K_FOREVER);
		ahora_ms = k_uptime_get();

		procesar_pulsador(ahora_ms);

		ret = sensor_sample_fetch(sensor);
		if (ret == -ENODATA) {
			/* Sin muestra nueva todavia: no es un fallo I2C. */
		} else if (ret < 0) {
			fallos_i2c_consecutivos++;
			if (fallos_i2c_consecutivos == 10 ||
			    (fallos_i2c_consecutivos > 10 &&
			     (fallos_i2c_consecutivos % 50) == 0)) {
				printk("[WARN] Fallos I2C repetidos LIS3DH: %d (rc=%d)\r\n",
				       fallos_i2c_consecutivos, ret);
			}
		} else {
			ret = sensor_channel_get(sensor, SENSOR_CHAN_ACCEL_XYZ,
						 accel);
			if (ret < 0) {
				fallos_i2c_consecutivos++;
				printk("[WARN] No se pudo leer aceleracion: %d\r\n", ret);
			} else {
				float x_g, y_g, z_g, mag_g;

				fallos_i2c_consecutivos = 0;
				x_g = valor_a_g(&accel[0]);
				y_g = valor_a_g(&accel[1]);
				z_g = valor_a_g(&accel[2]);
				mag_g = sqrtf(x_g * x_g + y_g * y_g + z_g * z_g);

				actualizar_fsm(mag_g, ahora_ms);
				if ((ahora_ms - ultimo_log_ms) >= 1000) {
					ultimo_log_ms = ahora_ms;
					printk("[INFO] %s |a|=%.2f g\r\n",
					       estado_nombre(estado_actual),
					       (double)mag_g);
				}
			}
		}

		comprobar_timeouts(ahora_ms);
		actualizar_salidas(ahora_ms);
	}
}
