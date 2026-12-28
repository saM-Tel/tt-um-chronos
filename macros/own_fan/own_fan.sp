.SUBCKT own_fan A B CI CN SN VDD VSS
*.PININFO A:I B:I CI:I CN:O SN:O VDD:B VSS:B
M1 x1 A VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M2 x1 B VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M3 CN CI x1 VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M4 x2 A VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M5 x2 B VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M6 CN CI x2 VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M7 s6 A VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M8 CN B s6 VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M9 s8 A VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M10 CN B s8 VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M11 x3 A VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M12 x3 B VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M13 x3 CI VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M14 SN CN x3 VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M15 x4 A VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M16 x4 B VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M17 x4 CI VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M18 SN CN x4 VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M19 s18 A VSS VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M20 s19 B s18 VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M21 SN CI s19 VSS sg13_lv_nmos w=0.740u l=130.00n ng=1 m=1
M22 s21 A VDD VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M23 s22 B s21 VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
M24 SN CI s22 VDD sg13_lv_pmos w=1.120u l=130.00n ng=1 m=1
.ENDS
