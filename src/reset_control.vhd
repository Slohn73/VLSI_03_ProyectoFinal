-- reset_control: reset comun de todos los bloques.
-- Reset activo con SW0 abajo o el boton presionado; se libera tras 20 ms estables.
library ieee;
use ieee.std_logic_1164.all;
entity reset_control is
    generic (G_RELEASE_CYCLES : positive := 1000000); -- 20 ms a 50 MHz
    port (clk, btn_reset, sw_habi : in std_logic; reset_out : out std_logic);
end entity;
architecture rtl of reset_control is
    signal request_reset : std_logic;
    signal sync1, sync2 : std_logic := '1';
    signal reset_reg : std_logic := '1';
    signal cnt : natural range 0 to G_RELEASE_CYCLES-1 := 0;
begin
    request_reset <= not btn_reset or not sw_habi;
    process(clk, request_reset)
    begin
        if request_reset='1' then sync1<='1'; sync2<='1';
        elsif rising_edge(clk) then sync1<='0'; sync2<=sync1; end if;
    end process;
    process(clk, request_reset)
    begin
        if request_reset='1' then reset_reg<='1'; cnt<=0;
        elsif rising_edge(clk) then
            if sync2='1' then reset_reg<='1'; cnt<=0;
            elsif cnt=G_RELEASE_CYCLES-1 then reset_reg<='0';
            else cnt<=cnt+1; reset_reg<='1'; end if;
        end if;
    end process;
    reset_out<=reset_reg;
end architecture;
