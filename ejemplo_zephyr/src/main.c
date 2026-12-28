/* Prueba del hardware en Zephyr: LIS3DH + pulsador + zumbador + LED.
 * Imprime |a| cinco veces por segundo. Cada pulsacion da un pitido corto.
 */
#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

#define USUARIO DT_PATH(zephyr_user)
#define G 9.80665

static const struct device *const acel = DEVICE_DT_GET(DT_NODELABEL(lis3dh));
static const struct gpio_dt_spec zumbador = GPIO_DT_SPEC_GET(USUARIO, zumbador_gpios);
static const struct gpio_dt_spec pulsador = GPIO_DT_SPEC_GET(USUARIO, pulsador_gpios);
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* Apaga el zumbador sin bloquear a nadie */
static void fin_pitido(struct k_timer *t)
{
	gpio_pin_set_dt(&zumbador, 0);
}
K_TIMER_DEFINE(tmr_pitido, fin_pitido, NULL);

/* Antirrebote: se lee el boton 20 ms despues del ultimo flanco */
static void lee_pulsador(struct k_work *w)
{
	static int anterior;
	int pulsado = gpio_pin_get_dt(&pulsador);

	if (pulsado == 1 && anterior == 0) {
		printk("Pulsacion\n");
		gpio_pin_set_dt(&zumbador, 1);
		k_timer_start(&tmr_pitido, K_MSEC(60), K_NO_WAIT);
	}
	anterior = pulsado;
}
K_WORK_DELAYABLE_DEFINE(trabajo_pulsador, lee_pulsador);

static void isr_pulsador(const struct device *dev, struct gpio_callback *cb,
			 uint32_t pines)
{
	k_work_reschedule(&trabajo_pulsador, K_MSEC(20));
}

int main(void)
{
	static struct gpio_callback cb;
	struct sensor_value v[3];
	int64_t siguiente;
	int n = 0;

	gpio_pin_configure_dt(&zumbador, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&pulsador, GPIO_INPUT);
	gpio_pin_interrupt_configure_dt(&pulsador, GPIO_INT_EDGE_BOTH);
	gpio_init_callback(&cb, isr_pulsador, BIT(pulsador.pin));
	gpio_add_callback(pulsador.port, &cb);

	if (!device_is_ready(acel)) {
		printk("El LIS3DH no responde\n");
	}

	siguiente = k_uptime_get();
	while (1) {
		/* Periodo fijo de 10 ms (100 Hz) */
		siguiente += 10;
		k_sleep(K_TIMEOUT_ABS_MS(siguiente));

		if (!device_is_ready(acel)) {
			continue;
		}

		/* -ENODATA solo indica que aun no hay muestra nueva */
		int err = sensor_sample_fetch(acel);

		if (err == 0) {
			err = sensor_channel_get(acel, SENSOR_CHAN_ACCEL_XYZ, v);
		} else if (err == -ENODATA) {
			err = 0;
		}

		if (++n < 20) {
			continue;
		}
		n = 0;
		gpio_pin_toggle_dt(&led);

		if (err) {
			printk("Error de lectura: %d\n", err);
			continue;
		}

		double x = sensor_value_to_double(&v[0]) / G;
		double y = sensor_value_to_double(&v[1]) / G;
		double z = sensor_value_to_double(&v[2]) / G;

		printk("ax=%.2f ay=%.2f az=%.2f |a|=%.2f g\n",
		       x, y, z, sqrt(x * x + y * y + z * z));
	}
	return 0;
}
