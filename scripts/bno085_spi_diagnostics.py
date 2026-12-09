"""Instrument BNO08x reset waits and bound streaming reads on M7."""
from pathlib import Path


def add_reset_counter(source):
    marker = 'static bool spihal_wait_for_int(void) {\n'
    reset = '  // Serial.println("Timed out!");\n  hal_hardwareReset();'
    if source.count(marker) != 1:
        raise RuntimeError('BNO08x SPI wait changed; review gyro reset diagnostics')
    before, wait = source.split(marker, 1)
    if not wait.startswith('  for (int i = 0; i < 500; i++)') or wait.count(reset) != 1:
        raise RuntimeError('BNO08x SPI timeout reset changed; review gyro reset diagnostics')
    state = '''static uint32_t spi_wait_resets = 0;
static uint32_t spi_stream_wait_timeouts = 0;
static bool bounded_spi_read = false;
static uint32_t spi_read_start_us = 0;

uint32_t bno085_spi_wait_reset_count() { return spi_wait_resets; }
uint32_t bno085_spi_stream_timeout_count() { return spi_stream_wait_timeouts; }

void bno085_set_bounded_spi_read(bool enabled) {
  bounded_spi_read = enabled;
  if (enabled) spi_read_start_us = micros();
}

'''
    bounded_wait = '''  // Budget both ready waits in one getSensorEvent() call together.
  // Startup and authorized recovery retain the vendor boot waits.
  if (bounded_spi_read) {
    while (digitalRead(_int_pin)) {
      if (uint32_t(micros() - spi_read_start_us) >= 2000U) {
        ++spi_stream_wait_timeouts;
        return false;
      }
      delayMicroseconds(20);
    }
    return true;
  }
'''
    decode_message = '    Serial.println("BNO08x - Error decoding sensor event");'
    if wait.count(decode_message) != 1:
        raise RuntimeError('BNO08x decode logging changed; review worker diagnostics')
    # SPI diagnostics are reported by the control loop, including after recovery.
    wait = wait.replace(decode_message, '    if (!spi_dev)\n  ' + decode_message, 1)
    return before + state + marker + bounded_wait + wait.replace(
        reset, '  ++spi_wait_resets;\n  hal_hardwareReset();', 1)


def install(build_env):
    def instrument_spi(library_env, node):
        original = Path(node.srcnode().get_abspath())
        generated = (Path(library_env.subst('$PROJECT_DIR')) / 'local_workspace' /
                     'generated_bno085' / library_env.subst('$PIOENV') / original.name)
        source = add_reset_counter(original.read_text())
        generated.parent.mkdir(parents=True, exist_ok=True)
        if not generated.exists() or generated.read_text() != source:
            generated.write_text(source)
        return library_env.Object(target=node.get_abspath() + '.o', source=str(generated))

    build_env.AddBuildMiddleware(instrument_spi, '*Adafruit BNO08x*Adafruit_BNO08x.cpp')


try:
    Import
except NameError:
    pass
else:
    Import('env')
    install(env)
