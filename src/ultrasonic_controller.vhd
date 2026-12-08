-- ============================================================================
-- ultrasonic_controller.vhd  -  6 sensores HC-SR04 (4 cardinales + 2 diagonales)
--
-- Puertos originales SIN CAMBIOS (los buses de 4 bits siguen siendo
-- frente/izq/der/atras). Los sensores diagonales se agregan AL FINAL de la
-- lista para no mover los cables del BDF:
--   FL = diagonal frontal-izquierdo (45 grados), FR = diagonal frontal-derecho.
--   diag_valid(0)/diag_no_echo(0) = FL ; diag_valid(1)/diag_no_echo(1) = FR.
--
-- Barrido secuencial (un sensor a la vez, sin interferencia entre ellos):
--   orden F, B, FL, R, L, FR (dos sensores vecinos nunca disparan seguidos).
--   G_MIN_INTERVAL_CYCLES = 2 000 000 (40 ms) -> barrido de ~240 ms, igual que
--   antes con 4 sensores. En la arena (<= 2 m) el eco regresa en < 12 ms.
--   Si aparecen lecturas fantasma, subir a 3 000 000 (60 ms, barrido 360 ms);
--   la FSM lo tolera (watchdog de 500 ms).
-- obstacle_detected(0) (LEDR4) se enciende tambien si un diagonal ve algo a
-- menos de D_DIAG_STOP con lectura valida.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
entity ultrasonic_controller is
    generic (G_MIN_INTERVAL_CYCLES : positive := 2000000);
    port (clk, reset : in std_logic;
          echo_front, echo_left, echo_right, echo_back : in std_logic;
          trig_front, trig_left, trig_right, trig_back : out std_logic;
          distance_front, distance_left, distance_right, distance_back : out std_logic_vector(8 downto 0);
          dist_valid, no_echo, obstacle_detected : out std_logic_vector(3 downto 0);
          busy, scan_done : out std_logic;
          -- Sensores diagonales (nuevos, al final)
          echo_fl, echo_fr : in std_logic := '0';
          trig_fl, trig_fr : out std_logic;
          distance_fl, distance_fr : out std_logic_vector(8 downto 0);
          diag_valid, diag_no_echo : out std_logic_vector(1 downto 0));
end entity;
architecture rtl of ultrasonic_controller is
    constant D_FRONT_STOP : natural := 18;
    constant D_SIDE_MIN : natural := 8;
    constant D_BACK_STOP : natural := 18;
    constant D_DIAG_STOP : natural := 8;
    -- Canales internos: 0 F, 1 L, 2 R, 3 B, 4 FL, 5 FR
    constant N : natural := 6;
    type seq_t is array(0 to N-1) of natural range 0 to N-1;
    constant SEQ : seq_t := (0, 3, 4, 2, 1, 5);   -- F, B, FL, R, L, FR
    type state_t is (ISSUE_START, WAIT_READER, WAIT_INTERVAL, ADVANCE_SENSOR, FINISH_SCAN);
    signal state : state_t := ISSUE_START;
    signal step : natural range 0 to N-1 := 0;
    signal ch : natural range 0 to N-1;
    signal cnt : natural range 0 to G_MIN_INTERVAL_CYCLES := 0;
    signal starts, dones, echoes, trigs, vals, misses : std_logic_vector(N-1 downto 0);
    type dist_array is array(0 to N-1) of std_logic_vector(8 downto 0);
    signal d : dist_array;
begin
    ch <= SEQ(step);
    echoes <= echo_fr & echo_fl & echo_back & echo_right & echo_left & echo_front;
    trig_front <= trigs(0); trig_left <= trigs(1); trig_right <= trigs(2); trig_back <= trigs(3);
    trig_fl <= trigs(4); trig_fr <= trigs(5);
    distance_front <= d(0); distance_left <= d(1); distance_right <= d(2); distance_back <= d(3);
    distance_fl <= d(4); distance_fr <= d(5);
    dist_valid <= vals(3 downto 0); no_echo <= misses(3 downto 0);
    diag_valid <= vals(5 downto 4); diag_no_echo <= misses(5 downto 4);
    obstacle_detected(0) <= '1' when vals(0) /= '1' or unsigned(d(0)) <= D_FRONT_STOP or
                                     (vals(4) = '1' and unsigned(d(4)) < D_DIAG_STOP) or
                                     (vals(5) = '1' and unsigned(d(5)) < D_DIAG_STOP) else '0';
    obstacle_detected(1) <= '1' when vals(1) /= '1' or unsigned(d(1)) < D_SIDE_MIN else '0';
    obstacle_detected(2) <= '1' when vals(2) /= '1' or unsigned(d(2)) < D_SIDE_MIN else '0';
    obstacle_detected(3) <= '1' when vals(3) /= '1' or unsigned(d(3)) <= D_BACK_STOP else '0';
    busy <= '0' when reset = '1' else '1';
    scan_done <= '1' when state = FINISH_SCAN and reset = '0' else '0';
    GEN_READERS: for i in 0 to N-1 generate
        starts(i) <= '1' when state = ISSUE_START and ch = i and reset = '0' else '0';
        READER: entity work.hc_sr04_reader port map(clk=>clk,reset=>reset,start=>starts(i),echo=>echoes(i),trig=>trigs(i),distance_cm=>d(i),valid=>vals(i),no_echo=>misses(i),busy=>open,done=>dones(i));
    end generate;
    process(clk)
    begin
        if rising_edge(clk) then
            if reset='1' then state<=ISSUE_START; step<=0; cnt<=0;
            else
                case state is
                    when ISSUE_START => cnt<=0; state<=WAIT_READER;
                    when WAIT_READER =>
                        if cnt<G_MIN_INTERVAL_CYCLES then cnt<=cnt+1; end if;
                        if dones(ch)='1' then
                            if cnt>=G_MIN_INTERVAL_CYCLES-1 then state<=ADVANCE_SENSOR;
                            else state<=WAIT_INTERVAL; end if;
                        end if;
                    when WAIT_INTERVAL =>
                        if cnt>=G_MIN_INTERVAL_CYCLES-1 then state<=ADVANCE_SENSOR;
                        else cnt<=cnt+1; end if;
                    when ADVANCE_SENSOR =>
                        if step=N-1 then state<=FINISH_SCAN;
                        else step<=step+1; state<=ISSUE_START; end if;
                    when FINISH_SCAN => step<=0; state<=ISSUE_START;
                end case;
            end if;
        end if;
    end process;
end architecture;
