-- display_control: HEX5-HEX4 duty izquierdo, HEX3-HEX2 duty derecho, HEX1-HEX0 estado.
-- LEDR0-3 luz, LEDR4-7 obstaculos, LEDR8 evasion/recuperacion, LEDR9 meta.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
entity display_control is
    port (light_detected, obstacle_detected, state_in : in std_logic_vector(3 downto 0);
          duty_left, duty_right : in std_logic_vector(7 downto 0);
          ledr : out std_logic_vector(9 downto 0);
          hex0, hex1, hex2, hex3, hex4, hex5 : out std_logic_vector(6 downto 0);
          hex_dp : out std_logic_vector(5 downto 0));
end entity;
architecture rtl of display_control is
    subtype seg is std_logic_vector(6 downto 0);
    function digit(n:natural) return seg is
    begin
        case n is
            when 0=>return "1000000"; when 1=>return "1111001";
            when 2=>return "0100100"; when 3=>return "0110000";
            when 4=>return "0011001"; when 5=>return "0010010";
            when 6=>return "0000010"; when 7=>return "1111000";
            when 8=>return "0000000"; when 9=>return "0010000";
            when others=>return "0111111";
        end case;
    end;
    function percent(d:std_logic_vector(7 downto 0)) return natural is
        variable n,p : natural;
    begin
        n:=to_integer(unsigned(d));
        if n=255 then return 100; end if;
        p:=(n*100+127)/255;
        if p>99 then return 99; else return p; end if;
    end;
    constant CHAR_H : seg := "0001001";
    constant CHAR_I : seg := "1111001"; -- I se representa como 1
    signal lp,rp : natural range 0 to 100;
    signal sn : natural range 0 to 15;
begin
    ledr(3 downto 0)<=light_detected;
    ledr(7 downto 4)<=obstacle_detected;
    ledr(8)<='1' when unsigned(state_in)>=4 and unsigned(state_in)<=9 else '0';
    ledr(9)<='1' when state_in="1010" else '0';
    lp<=percent(duty_left); rp<=percent(duty_right); sn<=to_integer(unsigned(state_in));
    hex5<=CHAR_H when lp=100 else digit(lp/10);
    hex4<=CHAR_I when lp=100 else digit(lp mod 10);
    hex3<=CHAR_H when rp=100 else digit(rp/10);
    hex2<=CHAR_I when rp=100 else digit(rp mod 10);
    hex1<=digit(sn/10) when sn<=11 else digit(15);
    hex0<=digit(sn mod 10) when sn<=11 else digit(15);
    hex_dp<=(others=>'1'); -- puntos decimales apagados, activos en bajo
end architecture;
