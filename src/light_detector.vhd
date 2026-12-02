library ieee;
use ieee.std_logic_1164.all;
entity light_detector is
    port (clk, reset : in std_logic;
          ldr_in : in std_logic_vector(3 downto 0);
          light_detected : out std_logic_vector(3 downto 0));
end entity;
architecture rtl of light_detector is
    -- bit 0 frontal, 1 izquierda, 2 derecha, 3 posterior.
    -- 1 invierte DO (activo en bajo); ajustar segun prueba real.
    constant ACTIVE_LOW : std_logic_vector(3 downto 0) := "1111";
    constant FILTER_CYCLES : positive := 500000; -- 10 ms a 50 MHz
    signal s1,s2 : std_logic_vector(3 downto 0) := ACTIVE_LOW;
    signal normalized, filtered : std_logic_vector(3 downto 0) := (others=>'0');
    type counter_array is array(0 to 3) of natural range 0 to FILTER_CYCLES-1;
    signal cnt : counter_array := (others=>0);
begin
    normalized <= s2 xor ACTIVE_LOW;
    light_detected <= filtered;
    process(clk)
    begin
        if rising_edge(clk) then
            if reset='1' then s1<=ACTIVE_LOW; s2<=ACTIVE_LOW;
                filtered<=(others=>'0'); cnt<=(others=>0);
            else
                s1<=ldr_in; s2<=s1;
                for i in 0 to 3 loop
                    if normalized(i)=filtered(i) then cnt(i)<=0;
                    elsif cnt(i)=FILTER_CYCLES-1 then filtered(i)<=normalized(i); cnt(i)<=0;
                    else cnt(i)<=cnt(i)+1; end if;
                end loop;
            end if;
        end if;
    end process;
end architecture;
