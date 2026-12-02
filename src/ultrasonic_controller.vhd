library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
entity ultrasonic_controller is
    generic (G_MIN_INTERVAL_CYCLES : positive := 3000000);
    port (clk, reset : in std_logic;
          echo_front, echo_left, echo_right, echo_back : in std_logic;
          trig_front, trig_left, trig_right, trig_back : out std_logic;
          distance_front, distance_left, distance_right, distance_back : out std_logic_vector(8 downto 0);
          dist_valid, no_echo, obstacle_detected : out std_logic_vector(3 downto 0);
          busy, scan_done : out std_logic);
end entity;
architecture rtl of ultrasonic_controller is
    constant D_FRONT_STOP : natural := 18;
    constant D_SIDE_MIN : natural := 8;
    constant D_BACK_STOP : natural := 18;
    type state_t is (ISSUE_START, WAIT_READER, WAIT_INTERVAL, ADVANCE_SENSOR, FINISH_SCAN);
    signal state : state_t := ISSUE_START;
    signal idx : natural range 0 to 3 := 0;
    signal cnt : natural range 0 to G_MIN_INTERVAL_CYCLES := 0;
    signal starts, dones, echoes, trigs, vals, misses : std_logic_vector(3 downto 0);
    type dist_array is array(0 to 3) of std_logic_vector(8 downto 0);
    signal d : dist_array;
begin
    echoes <= echo_back & echo_right & echo_left & echo_front;
    trig_front <= trigs(0); trig_left <= trigs(1); trig_right <= trigs(2); trig_back <= trigs(3);
    distance_front <= d(0); distance_left <= d(1); distance_right <= d(2); distance_back <= d(3);
    dist_valid <= vals; no_echo <= misses;
    obstacle_detected(0) <= '1' when vals(0) /= '1' or unsigned(d(0)) <= D_FRONT_STOP else '0';
    obstacle_detected(1) <= '1' when vals(1) /= '1' or unsigned(d(1)) < D_SIDE_MIN else '0';
    obstacle_detected(2) <= '1' when vals(2) /= '1' or unsigned(d(2)) < D_SIDE_MIN else '0';
    obstacle_detected(3) <= '1' when vals(3) /= '1' or unsigned(d(3)) <= D_BACK_STOP else '0';
    busy <= '0' when reset = '1' else '1';
    scan_done <= '1' when state = FINISH_SCAN and reset = '0' else '0';
    GEN_READERS: for i in 0 to 3 generate
        starts(i) <= '1' when state = ISSUE_START and idx = i and reset = '0' else '0';
        READER: entity work.hc_sr04_reader port map(clk=>clk,reset=>reset,start=>starts(i),echo=>echoes(i),trig=>trigs(i),distance_cm=>d(i),valid=>vals(i),no_echo=>misses(i),busy=>open,done=>dones(i));
    end generate;
    process(clk)
    begin
        if rising_edge(clk) then
            if reset='1' then state<=ISSUE_START; idx<=0; cnt<=0;
            else
                case state is
                    when ISSUE_START => cnt<=0; state<=WAIT_READER;
                    when WAIT_READER =>
                        if cnt<G_MIN_INTERVAL_CYCLES then cnt<=cnt+1; end if;
                        if dones(idx)='1' then
                            if cnt>=G_MIN_INTERVAL_CYCLES-1 then state<=ADVANCE_SENSOR;
                            else state<=WAIT_INTERVAL; end if;
                        end if;
                    when WAIT_INTERVAL =>
                        if cnt>=G_MIN_INTERVAL_CYCLES-1 then state<=ADVANCE_SENSOR;
                        else cnt<=cnt+1; end if;
                    when ADVANCE_SENSOR =>
                        if idx=3 then state<=FINISH_SCAN;
                        else idx<=idx+1; state<=ISSUE_START; end if;
                    when FINISH_SCAN => idx<=0; state<=ISSUE_START;
                end case;
            end if;
        end if;
    end process;
end architecture;
