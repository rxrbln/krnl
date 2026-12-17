#!/bin/sh
# Device tree test of the RISC-V boards, needs dtc and qemu-system-riscv64
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -e
cd "$(dirname "$0")/../../.."
out=build/riscv64-test
mkdir -p "$out"
dts=hal/riscv64/visionfive2/dts
clang -E -nostdinc -undef -x assembler-with-cpp -I$dts -I$dts/include $dts/visionfive2.dts |
	dtc -q -I dts -O dtb -o "$out/visionfive2.dtb"
duos=hal/riscv64/milkv-duos/dts
clang -E -nostdinc -undef -x assembler-with-cpp -I$duos -I$duos/include $duos/sg2000-milkv-duo-s.dts |
	dtc -q -I dts -O dtb -o "$out/sg2000-milkv-duo-s.dtb"
qemu-system-riscv64 -machine virt,dumpdtb="$out/virt.dtb" -smp 4 -m 3072 -display none 2>/dev/null
{
	echo '/dts-v1/; /memreserve/ 0x90000000 0x10000;'
	dtc -q -I dtb -O dts "$out/virt.dtb" | sed '/^\/dts-v1\//d'
	echo '/ { reserved-memory { #address-cells = <2>; #size-cells = <2>; ranges;'
	i=0
	while [ $i -lt 40 ]; do
		printf 'r%d@%x { reg = <0 0x%x 0 0x10000>; };\n' $i $((0xa0000000 + i * 0x200000)) $((0xa0000000 + i * 0x200000))
		i=$((i + 1))
	done
	echo '}; };'
} | dtc -q -I dts -O dtb -o "$out/reserved.dtb"
cat <<'EOF' | dtc -q -I dts -O dtb -o "$out/d1.dtb"
/dts-v1/;
/ {
	#address-cells = <2>;
	#size-cells = <2>;
	cpus {
		#address-cells = <1>;
		#size-cells = <0>;
		timebase-frequency = <24000000>;
		cpu@0 {
			device_type = "cpu";
			compatible = "thead,c906", "riscv";
			reg = <0>;
			riscv,isa = "rv64imafdc";
			riscv,isa-extensions = "i", "m", "a", "f", "d", "c", "xtheadmae", "xtheadvector";
			cpu0_intc: interrupt-controller {
				#interrupt-cells = <1>;
				interrupt-controller;
				compatible = "riscv,cpu-intc";
			};
		};
	};
	memory@40000000 {
		device_type = "memory";
		reg = <0x0 0x40000000 0x0 0x40000000>;
	};
	soc {
		#address-cells = <1>;
		#size-cells = <1>;
		ranges;
		plic: interrupt-controller@10000000 {
			compatible = "allwinner,sun20i-d1-plic", "thead,c900-plic";
			reg = <0x10000000 0x04000000>;
			interrupt-controller;
			#interrupt-cells = <2>;
			interrupts-extended = <&cpu0_intc 11>, <&cpu0_intc 9>;
			riscv,ndev = <176>;
		};
		serial@2500000 {
			compatible = "snps,dw-apb-uart";
			reg = <0x02500000 0x400>;
			reg-shift = <2>;
			reg-io-width = <4>;
			interrupts = <18 4>;
			status = "okay";
		};
		mmc@4020000 {
			compatible = "allwinner,sun20i-d1-mmc";
			reg = <0x04020000 0x1000>;
			interrupts = <56 4>;
			status = "okay";
		};
		mmc@4021000 {
			compatible = "allwinner,sun20i-d1-mmc";
			reg = <0x04021000 0x1000>;
			interrupts = <57 4>;
			status = "okay";
		};
		usb@4101000 {
			compatible = "allwinner,sun20i-d1-ehci", "generic-ehci";
			reg = <0x04101000 0x100>;
			interrupts = <46 4>;
			status = "okay";
		};
		usb@4101400 {
			compatible = "allwinner,sun20i-d1-ohci", "generic-ohci";
			reg = <0x04101400 0x100>;
			interrupts = <47 4>;
			status = "okay";
		};
		usb@4200000 {
			compatible = "allwinner,sun20i-d1-ehci", "generic-ehci";
			reg = <0x04200000 0x100>;
			interrupts = <49 4>;
			status = "okay";
		};
		usb@4200400 {
			compatible = "allwinner,sun20i-d1-ohci", "generic-ohci";
			reg = <0x04200400 0x100>;
			interrupts = <50 4>;
			status = "okay";
		};
		ethernet@4500000 {
			compatible = "allwinner,sun20i-d1-emac";
			reg = <0x04500000 0x10000>;
			interrupts = <62 4>;
			local-mac-address = [02 11 22 33 44 55];
			status = "okay";
		};
	};
};
EOF
${HOSTCXX:-clang++} -std=c++20 -Wall -Wextra -Werror -Iinclude hal/riscv64/test/platform_test.cc -o "$out/platform_test"
"$out/platform_test" "$out/visionfive2.dtb" "$out/virt.dtb" "$out/reserved.dtb" "$out/d1.dtb" "$out/sg2000-milkv-duo-s.dtb"
