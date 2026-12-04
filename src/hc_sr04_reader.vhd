-- ============================================================================
-- hc_sr04_reader.vhd  -  lector individual HC-SR04 (instanciado 4 veces por
-- ultrasonic_controller). Interfaz IDENTICA a la version anterior.
--
-- Cambio 1 (timing): la distancia ya no se calcula con cnt/2900 (divisor
--   combinacional de 21 bits entre registros a 50 MHz). Se usa un preescalador
--   que incrementa un contador de centimetros cada 2900 ciclos (58 us).
--   El resultado es exactamente floor(ciclos/2900), igual que antes.
-- Cambio 2 (coherencia): si ECHO subio tras el disparo y sigue alto al llegar
--   a MAX_PULSE (40 ms), el sensor SI respondio pero no hubo eco dentro de
--   400 cm: se reporta d=511, valid=0, no_echo=1 (antes no_echo=0). Un ECHO
--   atascado en alto se detecta en la siguiente lectura (ECHO alto al iniciar)
--   y da no_echo=0, por lo que nunca acumula dos confirmaciones seguidas.
--
-- Codificacion de salida:
--   2..400 cm, valid=1, no_echo=0 : medicion valida
--   d=0,       valid=0, no_echo=0 : pulso completo < 2 cm (objeto pegado)
--   d=511,     valid=0, no_echo=1 : sin eco dentro del alcance (> 400 cm)
--   d=511,     valid=0, no_echo=0 : desconocido (sin flanco o ECHO alto al iniciar)
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity hc_sr04_reader is
    port (clk, reset, start, echo : in std_logic;
          trig : out std_logic;
          distance_cm : out std_logic_vector(8 downto 0);
          valid, no_echo, busy, done : out std_logic);
end entity;

architecture rtl of hc_sr04_reader is
    constant TRIG_CYCLES   : positive := 500;      -- 10 us
    constant WAIT_CYCLES   : positive := 1250000;  -- 25 ms para la subida de ECHO
    constant MAX_PULSE     : positive := 2000000;  -- 40 ms de ECHO alto maximo
    constant CYCLES_PER_CM : positive := 2900;     -- 58 us por cm (ida y vuelta)
    constant MAX_CM        : natural  := 400;
    type state_t is (IDLE, TRIGGER, WAIT_ECHO, MEASURE_ECHO);
    signal state : state_t := IDLE;
    signal cnt   : natural range 0 to MAX_PULSE := 0;
    signal sub   : natural range 0 to CYCLES_PER_CM-1 := 0;
    signal cm    : natural range 0 to 511 := 0;
    signal em, es : std_logic := '0';
    signal d : natural range 0 to 511 := 511;
    signal v, ne, dn : std_logic := '0';
begin
    trig <= '1' when state = TRIGGER and reset = '0' else '0';
    busy <= '0' when state = IDLE else '1';
    distance_cm <= std_logic_vector(to_unsigned(d, 9));
    valid <= v; no_echo <= ne; done <= dn;

    process(clk)
    begin
        if rising_edge(clk) then
            if reset = '1' then
                state <= IDLE; cnt <= 0; sub <= 0; cm <= 0; em <= '0'; es <= '0';
                d <= 511; v <= '0'; ne <= '0'; dn <= '0';
            else
                em <= echo; es <= em; dn <= '0';   -- sincronizador de 2 FF
                case state is
                    when IDLE =>
                        cnt <= 0;
                        if start = '1' then
                            if es = '0' then state <= TRIGGER;
                            else
                                -- ECHO ya alto antes de disparar: fallo o atasco.
                                d <= 511; v <= '0'; ne <= '0'; dn <= '1';
                            end if;
                        end if;

                    when TRIGGER =>
                        if cnt = TRIG_CYCLES-1 then cnt <= 0; state <= WAIT_ECHO;
                        else cnt <= cnt+1; end if;

                    when WAIT_ECHO =>
                        if es = '1' then
                            cnt <= 1; sub <= 1; cm <= 0; state <= MEASURE_ECHO;
                        elsif cnt = WAIT_CYCLES-1 then
                            -- Sin flanco: sensor ausente, sin alimentacion o fallo.
                            d <= 511; v <= '0'; ne <= '0'; dn <= '1'; state <= IDLE;
                        else cnt <= cnt+1; end if;

                    when MEASURE_ECHO =>
                        if es = '0' then
                            -- Pulso completo: cm = floor(ciclos / 2900).
                            v <= '0'; ne <= '0'; d <= 511;
                            if cm < 2 then d <= 0;
                            elsif cm <= MAX_CM then d <= cm; v <= '1';
                            else ne <= '1'; end if;
                            dn <= '1'; state <= IDLE;
                        elsif cnt = MAX_PULSE then
                            -- Respondio pero no regreso eco en 40 ms: fuera de alcance.
                            d <= 511; v <= '0'; ne <= '1'; dn <= '1'; state <= IDLE;
                        else
                            cnt <= cnt+1;
                            if sub = CYCLES_PER_CM-1 then
                                sub <= 0;
                                if cm < 511 then cm <= cm+1; end if;
                            else sub <= sub+1; end if;
                        end if;
                end case;
            end if;
        end if;
    end process;
end architecture;
