.SUBCKT own_mem1 D0 W Q0 VDD VSS
*.PININFO D0:I W:I Q0:O VDD:B VSS:B
M1 wn W VSS VSS sg13_lv_nmos w=0.420u l=130.00n ng=1 m=1
M2 wn W VDD VDD sg13_lv_pmos w=0.640u l=130.00n ng=1 m=1
M3 a0 D0 VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M4 m0 W a0 VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M5 b0 D0 VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M6 m0 wn b0 VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M7 c0 Q0 VSS VSS sg13_lv_nmos w=0.300u l=130.00n ng=1 m=1
M8 m0 wn c0 VSS sg13_lv_nmos w=0.300u l=130.00n ng=1 m=1
M9 d0 Q0 VDD VDD sg13_lv_pmos w=0.420u l=130.00n ng=1 m=1
M10 m0 W d0 VDD sg13_lv_pmos w=0.420u l=130.00n ng=1 m=1
M11 Q0 m0 VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M12 Q0 m0 VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
.ENDS
