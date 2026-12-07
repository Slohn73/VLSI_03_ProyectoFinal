-- ============================================================================
-- light_detector.vhd  -  4 LDR de navegacion + 5o LDR de meta
--
-- Los puertos originales (ldr_in, light_detected) no cambian. Se agregan al
-- FINAL de cada lista, para no mover los cables del BDF:
--   ldr_goal_in   : DO del 5o modulo LDR (meta). PIN_W11, JP1 pin 22.
--   goal_detected : '1' cuando el 5o LDR ve luz (sincronizado y filtrado).
-- El 5o LDR se calibra POCO sensible (potenciometro) para que solo se active
-- con el foco muy cerca; va al frente, dentro de un tubo opaco.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
entity light_detector is
    port (clk, reset : in std_logic;
          ldr_in : in std_logic_vector(3 downto 0);
          ldr_goal_in : in std_logic := '1';            -- 5o LDR (meta)
          light_detected : out std_logic_vector(3 downto 0);
          goal_detected : out std_logic);               -- 5o LDR filtrado
end entity;
architecture rtl of light_detector is
    -- bit 0 frontal, 1 izquierda, 2 derecha, 3 posterior; bit 4 = LDR de meta.
    -- 1 invierte DO (activo en bajo); ajustar segun prueba real.
    constant ACTIVE_LOW : std_logic_vector(4 downto 0) := "11111";
    constant FILTER_CYCLES : positive := 500000; -- 10 ms a 50 MHz
    signal s1,s2 : std_logic_vector(4 downto 0) := ACTIVE_LOW;
    signal normalized, filtered : std_logic_vector(4 downto 0) := (others=>'0');
    type counter_array is array(0 to 4) of natural range 0 to FILTER_CYCLES-1;
    signal cnt : counter_array := (others=>0);
begin
    normalized <= s2 xor ACTIVE_LOW;
    light_detected <= filtered(3 downto 0);
    goal_detected  <= filtered(4);
    process(clk)
    begin
        if rising_edge(clk) then
            if reset='1' then s1<=ACTIVE_LOW; s2<=ACTIVE_LOW;
                filtered<=(others=>'0'); cnt<=(others=>0);
            else
                s1<=ldr_goal_in & ldr_in; s2<=s1;
                for i in 0 to 4 loop
                    if normalized(i)=filtered(i) then cnt(i)<=0;
                    elsif cnt(i)=FILTER_CYCLES-1 then filtered(i)<=normalized(i); cnt(i)<=0;
                    else cnt(i)<=cnt(i)+1; end if;
                end loop;
            end if;
        end if;
    end process;
end architecture;
