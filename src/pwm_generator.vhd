-- ============================================================================
-- pwm_generator.vhd  -  PWM de 8 bits para dos motores. Interfaz IDENTICA.
--
-- Cambio (timing y exactitud): el periodo es 255*STEP ciclos, con
--   STEP = round(CLK_FREQ_HZ / (PWM_FREQ_HZ*255)) = 10 para 50 MHz y 20 kHz.
--   Periodo = 2550 ciclos -> 19.61 kHz (>= 18 kHz exigidos).
--   Umbral = duty*STEP: multiplicacion por constante, sin divisor.
--   duty=0 -> siempre 0; duty=255 -> siempre 1; cada LSB = 0.39 % exacto.
--   Antes: periodo 2500 y umbral (duty*2500+127)/255 (divisor combinacional).
-- El umbral se actualiza solo al final de cada periodo (sin pulsos cortados).
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity pwm_generator is
    generic (CLK_FREQ_HZ : positive := 50000000; PWM_FREQ_HZ : positive := 20000);
    port (clk, reset : in std_logic;
          duty_left, duty_right : in std_logic_vector(7 downto 0);
          pwm_left, pwm_right : out std_logic);
end entity;

architecture rtl of pwm_generator is
    constant STEP   : positive := (CLK_FREQ_HZ + (PWM_FREQ_HZ*255)/2) / (PWM_FREQ_HZ*255);
    constant PERIOD : positive := 255*STEP;
    signal cnt   : natural range 0 to PERIOD-1 := 0;
    signal tl, tr : natural range 0 to PERIOD := 0;
begin
    assert CLK_FREQ_HZ/PERIOD >= 18000
        report "pwm_generator: frecuencia PWM menor a 18 kHz" severity failure;

    pwm_left  <= '1' when cnt < tl and reset = '0' else '0';
    pwm_right <= '1' when cnt < tr and reset = '0' else '0';

    process(clk)
    begin
        if rising_edge(clk) then
            if reset = '1' then
                cnt <= 0; tl <= 0; tr <= 0;
            elsif cnt = PERIOD-1 then
                cnt <= 0;
                tl <= to_integer(unsigned(duty_left))  * STEP;
                tr <= to_integer(unsigned(duty_right)) * STEP;
            else
                cnt <= cnt + 1;
            end if;
        end if;
    end process;
end architecture;
