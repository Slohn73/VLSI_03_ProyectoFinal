-- maneuver_timer: temporizador en milisegundos para giros, retrocesos y avances cortos.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
entity maneuver_timer is
    port (clk, reset, start, cancel : in std_logic;
          duration_ms : in std_logic_vector(15 downto 0);
          done, busy : out std_logic);
end entity;
architecture rtl of maneuver_timer is
    constant CYCLES_PER_MS : positive := 50000;
    signal cnt : natural range 0 to CYCLES_PER_MS-1 := 0;
    signal remaining : natural range 0 to 65535 := 0;
    signal b,d : std_logic := '0';
begin
    busy<=b; done<=d;
    process(clk)
    begin
        if rising_edge(clk) then
            d<='0';
            if reset='1' or cancel='1' then cnt<=0; remaining<=0; b<='0';
            elsif b='0' then
                if start='1' then cnt<=0;
                    if unsigned(duration_ms)=0 then d<='1';
                    else remaining<=to_integer(unsigned(duration_ms)); b<='1'; end if;
                end if;
            elsif cnt=CYCLES_PER_MS-1 then
                cnt<=0;
                if remaining=1 then remaining<=0; b<='0'; d<='1';
                else remaining<=remaining-1; end if;
            else cnt<=cnt+1; end if;
        end if;
    end process;
end architecture;
