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
    constant TRIG_CYCLES : positive := 500;      -- 10 us
    constant WAIT_CYCLES : positive := 1250000;  -- 25 ms
    constant MAX_PULSE : positive := 2000000;   -- 40 ms
    constant CYCLES_PER_CM : positive := 2900;
    type state_t is (IDLE, TRIGGER, WAIT_ECHO, MEASURE_ECHO);
    signal state : state_t := IDLE;
    signal cnt : natural range 0 to MAX_PULSE := 0;
    signal em, es : std_logic := '0';
    signal d : natural range 0 to 511 := 511;
    signal v, ne, dn : std_logic := '0';
begin
    trig <= '1' when state = TRIGGER and reset = '0' else '0';
    busy <= '0' when state = IDLE else '1';
    distance_cm <= std_logic_vector(to_unsigned(d,9));
    valid <= v; no_echo <= ne; done <= dn;
    process(clk)
        variable cm : natural;
    begin
        if rising_edge(clk) then
            if reset = '1' then
                state <= IDLE; cnt <= 0; em <= '0'; es <= '0';
                d <= 511; v <= '0'; ne <= '0'; dn <= '0';
            else
                em <= echo; es <= em; dn <= '0';
                case state is
                    when IDLE =>
                        cnt <= 0;
                        if start = '1' then
                            if es = '0' then state <= TRIGGER;
                            else d <= 511; v <= '0'; ne <= '0'; dn <= '1'; end if;
                        end if;
                    when TRIGGER =>
                        if cnt = TRIG_CYCLES-1 then cnt <= 0; state <= WAIT_ECHO;
                        else cnt <= cnt+1; end if;
                    when WAIT_ECHO =>
                        if es = '1' then cnt <= 1; state <= MEASURE_ECHO;
                        elsif cnt = WAIT_CYCLES-1 then
                            -- Sin flanco: sensor ausente, fallo o falta de respuesta.
                            d <= 511; v <= '0'; ne <= '0'; dn <= '1'; state <= IDLE;
                        else cnt <= cnt+1; end if;
                    when MEASURE_ECHO =>
                        if es = '0' then
                            cm := cnt / CYCLES_PER_CM;
                            v <= '0'; ne <= '0'; d <= 511;
                            if cm < 2 then d <= 0; -- Demasiado cerca / fuera de rango inferior.
                            elsif cm <= 400 then d <= cm; v <= '1';
                            else ne <= '1'; end if; -- Pulso completo fuera de alcance.
                            dn <= '1'; state <= IDLE;
                        elsif cnt = MAX_PULSE then
                            -- ECHO atascado: no asumir espacio libre.
                            d <= 511; v <= '0'; ne <= '0'; dn <= '1'; state <= IDLE;
                        else cnt <= cnt+1; end if;
                end case;
            end if;
        end if;
    end process;
end architecture;
