-- motor_control: traduce el comando de la FSM a las senales del TB6612FNG.
-- Freno en STOP y 30 ms de tiempo muerto al invertir el sentido de una rueda.
library ieee;
use ieee.std_logic_1164.all;
entity motor_control is
    generic (CLK_FREQ_HZ : positive := 50000000;
             DEAD_TIME_MS : natural := 30;
             BRAKE_ON_STOP : boolean := true;
             INVERT_LEFT : boolean := false; INVERT_RIGHT : boolean := false);
    port (clk, reset : in std_logic;
          command : in std_logic_vector(2 downto 0);
          speed_left, speed_right : in std_logic_vector(7 downto 0);
          ain1, ain2, bin1, bin2, stby : out std_logic;
          duty_left, duty_right : out std_logic_vector(7 downto 0);
          motor_ready : out std_logic);
end entity;
architecture rtl of motor_control is
    constant DEAD_CYCLES : natural := (CLK_FREQ_HZ/1000)*DEAD_TIME_MS;
    signal quiet : natural range 0 to DEAD_CYCLES := 0;
    signal dl,dr,last_l,last_r,move_req : std_logic := '0';
    signal a1,a2,b1,b2,en,ready : std_logic := '0';
    signal applied : std_logic_vector(2 downto 0) := "000";
    signal l,r : std_logic_vector(7 downto 0) := (others=>'0');
begin
    move_req <= '1' when command="001" or command="010" or command="011" or command="100" else '0';
    dl <= '1' when command="010" or command="011" else '0';
    dr <= '1' when command="010" or command="100" else '0';
    ain1<=a2 when INVERT_LEFT else a1; ain2<=a1 when INVERT_LEFT else a2;
    bin1<=b2 when INVERT_RIGHT else b1; bin2<=b1 when INVERT_RIGHT else b2;
    stby<=en when reset='0' else '0';
    duty_left<=l when reset='0' else (others=>'0');
    duty_right<=r when reset='0' else (others=>'0');
    motor_ready<=ready when applied=command and reset='0' else '0';
    process(clk)
    begin
        if rising_edge(clk) then
            if reset='1' then
                a1<='0'; a2<='0'; b1<='0'; b2<='0'; en<='0'; ready<='0';
                l<=(others=>'0'); r<=(others=>'0'); quiet<=0;
                last_l<='0'; last_r<='0'; applied<="000";
            elsif move_req='0' then
                l<=(others=>'0'); r<=(others=>'0');
                if BRAKE_ON_STOP then a1<='1'; a2<='1'; b1<='1'; b2<='1'; en<='1';
                else a1<='0'; a2<='0'; b1<='0'; b2<='0'; en<='0'; end if;
                if quiet<DEAD_CYCLES then quiet<=quiet+1; end if;
                ready<='1'; applied<=command;
            elsif (dl/=last_l or dr/=last_r) and quiet<DEAD_CYCLES then
                a1<='1'; a2<='1'; b1<='1'; b2<='1'; en<='1';
                l<=(others=>'0'); r<=(others=>'0'); ready<='0'; quiet<=quiet+1;
            else
                a1<=not dl; a2<=dl; b1<=not dr; b2<=dr; en<='1';
                l<=speed_left; r<=speed_right; last_l<=dl; last_r<=dr;
                quiet<=0; applied<=command; ready<='1';
            end if;
        end if;
    end process;
end architecture;
