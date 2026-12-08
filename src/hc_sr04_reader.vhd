-- hc_sr04_reader: lector de un HC-SR04 (TRIG de 10 us, 1 cm cada 58 us de ECHO).
-- Salida: 2-400 cm valida | d=0 muy cerca | no_echo=1 sin eco en 400 cm | d=511 desconocida.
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
                            d <= 511; v <= '0'; ne <= '0'; dn <= '1'; state <= IDLE;
                        else cnt <= cnt+1; end if;

                    when MEASURE_ECHO =>
                        if es = '0' then
                            v <= '0'; ne <= '0'; d <= 511;
                            if cm < 2 then d <= 0;
                            elsif cm <= MAX_CM then d <= cm; v <= '1';
                            else ne <= '1'; end if;
                            dn <= '1'; state <= IDLE;
                        elsif cnt = MAX_PULSE then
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
