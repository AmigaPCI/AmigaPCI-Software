#
# Makefile to build AmigaOS/68k tools using Bebbo's GCC cross-compiler.
#

BEC_PROG     := bec
BECKY_PROG   := becky
BEC_TOOL     := bectool
BEC_TOOL_INFO := bectool.info
FLASH_PROG   := apciflash
ACONF_PROG   := apciaconf
ASCAN_PROG   := apciscan
PCI_PROG     := pci
APCIROM_PROG := apcirom
WELCOME_PROG := welcome
LINETEST_PROG := linetest
BECFS_PROG   := becfs
BECFSROM_PROG := becfsrom
BECFSROM_PROG_D := becfsrom_d

ALL_PROGS    := $(BEC_PROG) $(BECKY_PROG) $(BEC_TOOL) $(BEC_TOOL_INFO) $(FLASH_PROG) $(ACONF_PROG) $(ASCAN_PROG) $(PCI_PROG) $(APCIROM_PROG) $(WELCOME_PROG) $(LINETEST_PROG) \
		$(BECFS_PROG) $(BECFSROM_PROG) $(BECFSROM_PROG_D)

OBJDIR       := objs
BEC_OBJDIR   := objs.bec
ROM_OBJDIR   := objs.rom
BECFS_OBJDIR := objs.becfs
BECFSROM_OBJDIR := objs.becfsrom
BECFSROM_OBJDIR_D := objs.becfsrom_d
CRC32_C      := ../fw/crc32.c
BEC_SRCS     := bec.c bec_fw.c becmsg.c $(CRC32_C)
BEC_HDRS     := becmsg.h bec_fw.h ../fw/crc32.h ../fw/bec_cmd.h
BECTOOL_SRCS := bectool.c bec_fw.c becmsg.c $(CRC32_C)
BECTOOL_HDRS := becmsg.h bec_fw.h ../fw/crc32.h ../fw/bec_cmd.h
BECKY_SRCS   := becky.c becmsg.c $(CRC32_C)
BECKY_HDRS   := becmsg.h ../fw/crc32.h ../fw/bec_cmd.h \
	        ../fw/amiga_kbd_codes.h ../fw/hid_kbd_codes.h
FLASH_SRCS   := apciflash.c cpu_control.c
FLASH_HDRS   := cpu_control.h
ACONF_SRCS   := apciaconf.c
ACONF_HDRS   :=
ASCAN_SRCS   := apciscan.c pci_access.c
ASCAN_HDRS   := pci_access.h
PCI_SRCS     := pci.c pci_access.c strtox.c
PCI_HDRS     := pci_access.h
APCIROM_SRCS := apcirom.c my_createtask.c apcibanner.c printf.c rom_end.c
APCIROM_HDRS :=
WELCOME_SRCS := welcome.c
LINETEST_SRCS := linetest.c
# becfs: AmigaPCI BEC USB storage filesystem (from KickSmash smashfs)
BECFS_COMMON := fs_hand.c fs_timer.c fs_vol.c fs_packet.c bec_file.c becmsg.c \
		$(CRC32_C)
BECFS_SRCS   := $(BECFS_COMMON) printf.c
BECFS_HDRS   := fs_hand.h fs_packet.h fs_timer.h fs_vol.h bec_file.h becmsg.h \
		printf.h util.h ../fw/bec_cmd.h ../fw/crc32.h
# becfsrom is built with NO_DEBUG, which removes all printf() calls, so
# printf.c is only linked into becfsrom_d. rom_end.c must be last.
BECFSROM_SRCS := fs_rom.c $(BECFS_COMMON) my_createtask.c rom_string.c
LINETEST_HDRS :=

CC      := m68k-amigaos-gcc
CFLAGS  := -Wall -Wextra -Wno-pointer-sign -Wno-format -Wno-strict-aliasing
CFLAGS  += -Wno-sign-compare -fomit-frame-pointer -I../fw -mcpu=68060 -DAMIGAOS -mcrt=clib2
CFLAGS_ROM := -DAPCIROM -fbaserel -resident -mcpu=68060
# bec, bectool, becky, becfs, becfsrom and becfsrom_d run on any 68k CPU
CPU_68000  := -m68000 -mtune=68060
LDFLAGS = -Xlinker -Map=$(OBJDIR)/$@.map -Wa,-a > $(OBJDIR)/$@_prog.lst -mcrt=clib2 -lgcc -lc -lamiga
LDFLAGS_ROM = -nostdlib -lgcc -lc -lamiga -Xlinker --verbose -Tapcirom.ld -mcrt=clib2 -fbaserel
LDFLAGS_WELCOME = -Xlinker -Map=$(OBJDIR)/$@.map -Wa,-a > $(OBJDIR)/$@_prog.lst -noixemul -lamiga

STRIP	:= m68k-amigaos-strip

BUILD_TIMESTAMP := $(shell date '+%Y-%m-%d %H:%M:%S')
DATE := $(word 1,$(BUILD_TIMESTAMP))
TIME := $(word 2,$(BUILD_TIMESTAMP))
CFLAGS += -DBUILD_DATE=\"$(DATE)\" -DBUILD_TIME=\"$(TIME)\"

VERSION := $(shell awk '/Version/{print $$2}' ../fw/version.c)
CFLAGS += -DVERSION=\"$(VERSION)\"
PROGVER := bec_$(VERSION)

NDK_PATH := /opt/amiga/m68k-amigaos/ndk-include
VASM     := vasmm68k_mot

CFLAGS  += -Os
QUIET   := @

#LDFLAGS += -g
#CFLAGS  += -g

# If verbose is specified with no other targets, then build everything
ifeq ($(MAKECMDGOALS),verbose)
verbose: all
endif
ifeq (,$(filter verbose timed, $(MAKECMDGOALS)))
QUIET   := @
else
QUIET   :=
endif

ifeq (, $(shell which $(CC) 2>/dev/null ))
$(error "No $(CC) in PATH: maybe do PATH=$$PATH:/opt/amiga13/bin")
endif

all: $(ALL_PROGS)
	@:

gdb:
	m68k-amigaos-gdb $(BEC_PROG)

TEST :=
define DEPEND_SRC
# The following line creates a rule for an object file to depend on a
# given source file.
$(patsubst %,$(2)/%,$(filter-out $(2)/%,$(basename $(notdir $(1))).o)) $(filter $(2)/%,$(basename $(1)).o): $(1)
# The following line adds that object to macro containing the list of objects
$(3) += $(patsubst %,$(2)/%,$(filter-out $(2)/%,$(basename $(notdir $(1))).o))
endef

$(foreach SRCFILE,$(BEC_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(BEC_OBJDIR),BEC_OBJS)))
$(foreach SRCFILE,$(BECKY_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(BEC_OBJDIR),BECKY_OBJS)))
$(foreach SRCFILE,$(BECTOOL_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(BEC_OBJDIR),BECTOOL_OBJS)))
$(foreach SRCFILE,$(FLASH_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(OBJDIR),FLASH_OBJS)))
$(foreach SRCFILE,$(ACONF_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(OBJDIR),ACONF_OBJS)))
$(foreach SRCFILE,$(ASCAN_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(OBJDIR),ASCAN_OBJS)))
$(foreach SRCFILE,$(PCI_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(OBJDIR),PCI_OBJS)))
$(foreach SRCFILE,$(APCIROM_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(ROM_OBJDIR),APCIROM_OBJS)))
$(foreach SRCFILE,$(WELCOME_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(OBJDIR),WELCOME_OBJS)))
$(foreach SRCFILE,$(LINETEST_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(OBJDIR),LINETEST_OBJS)))
$(foreach SRCFILE,$(BECFS_SRCS),$(eval $(call DEPEND_SRC,$(SRCFILE),$(BECFS_OBJDIR),BECFS_OBJS)))
$(foreach SRCFILE,$(BECFSROM_SRCS) rom_end.c,$(eval $(call DEPEND_SRC,$(SRCFILE),$(BECFSROM_OBJDIR),BECFSROM_OBJS)))
$(foreach SRCFILE,$(BECFSROM_SRCS) printf.c rom_end.c,$(eval $(call DEPEND_SRC,$(SRCFILE),$(BECFSROM_OBJDIR_D),BECFSROM_OBJS_D)))

OBJS := $(sort $(BEC_OBJS) $(BECKY_OBJS) $(BECTOOL_OBJS) $(FLASH_OBJS) $(ACONF_OBJS) $(ASCAN_OBJS) $(PCI_OBJS) $(APCIROM_OBJS) $(WELCOME_OBJS) $(LINETEST_OBJS) $(BECFS_OBJS) $(BECFSROM_OBJS) $(BECFSROM_OBJS_D))

$(BEC_OBJS): $(BEC_HDRS) | $(BEC_OBJDIR)
$(BEC_OBJS): CFLAGS := $(filter-out -mcpu=68060,$(CFLAGS)) $(CPU_68000)
$(BECKY_OBJS): $(BECKY_HDRS) | $(BEC_OBJDIR)
$(BECTOOL_OBJS): $(BECTOOL_HDRS) | $(BEC_OBJDIR)
$(BECTOOL_OBJS): CFLAGS := $(filter-out -mcpu=68060,$(CFLAGS)) $(CPU_68000)
$(BECKY_OBJS): CFLAGS := $(filter-out -mcpu=68060,$(CFLAGS)) $(CPU_68000)
$(FLASH_OBJS): $(FLASH_HDRS)
$(ACONF_OBJS): $(ACONF_HDRS)
$(ASCAN_OBJS): $(ASCAN_HDRS)
$(PCI_OBJS): $(PCI_HDRS)
$(APCIROM_OBJS): $(APCIROM_HDRS) | $(ROM_OBJDIR)
$(APCIROM_OBJS):: CFLAGS += $(CFLAGS_ROM) -DNO_DEBUG
$(ACONF_PROG):: LDFLAGS := -Xlinker -Map=$(OBJDIR)/$@.map -Wa,-a -noixemul > $(OBJDIR)/$@.lst
$(WELCOME_OBJS): $(WELCOME_HDRS)
$(LINETEST_OBJS): $(LINETEST_HDRS)
$(LINETEST_OBJS):: CFLAGS := $(filter-out -mcrt=clib2,$(CFLAGS)) -m68040 -noixemul

# becfs uses its own printf (printf.c), not clib2, as smashfs does
BECFS_CFLAGS    := $(filter-out -mcrt=clib2 -mcpu=68060,$(CFLAGS)) $(CPU_68000) -DBECFS
BECFSROM_CFLAGS := $(BECFS_CFLAGS) -DROMFS -fbaserel -resident
$(BECFS_OBJS): CFLAGS := $(BECFS_CFLAGS)
$(BECFSROM_OBJS): CFLAGS := $(BECFSROM_CFLAGS) -DNO_DEBUG
$(BECFSROM_OBJS_D): CFLAGS := $(BECFSROM_CFLAGS)
$(BECFS_OBJS) $(BECFSROM_OBJS) $(BECFSROM_OBJS_D): $(BECFS_HDRS)
$(BECFS_OBJS): | $(BECFS_OBJDIR)
$(BECFSROM_OBJS): | $(BECFSROM_OBJDIR)
$(BECFSROM_OBJS_D): | $(BECFSROM_OBJDIR_D)
LDFLAGS_BECFS = -Xlinker -Map=$(BECFS_OBJDIR)/$@.map -lgcc -lamiga -noixemul $(CPU_68000)
# Do not use -ffunction-sections for the ROM builds: this toolchain's linker
# mislinks PC-relative calls between sections of the same object.
# becfsrom.ld differs from apcirom.ld only in naming the debug output section
# .dwarf (as smashfsrom's fs_rom.ld does). With .dwarf2, the GCC 13
# toolchain's linker emits a HUNK_DEBUG with relocations which its strip
# can not parse ("file format not recognized").
LDFLAGS_BECFSROM = -nostdlib -lgcc -lamiga -lc -Tbecfsrom.ld -mcrt=clib2 \
		   -fbaserel -nostartfiles $(CPU_68000)

$(OBJS): Makefile | $(OBJDIR)
	@echo Building $@
	$(QUIET)$(CC) $(CFLAGS) -c $(filter %.c,$^) -Wa,-a,-ad >$(@:.o=.lst) -o $@

$(BEC_PROG): $(BEC_OBJS)
$(BECKY_PROG): $(BECKY_OBJS)
$(FLASH_PROG): $(FLASH_OBJS)
$(ACONF_PROG): $(ACONF_OBJS)
$(ASCAN_PROG): $(ASCAN_OBJS)
$(PCI_PROG): $(PCI_OBJS)
$(BEC_TOOL): $(BECTOOL_OBJS)
$(APCIROM_PROG): $(APCIROM_OBJS) apcirom.ld
$(WELCOME_PROG): $(WELCOME_OBJS)
$(LINETEST_PROG): $(LINETEST_OBJS)

# Workbench icon for BECTool
$(BEC_TOOL_INFO): gen_bectool_info.py
	@echo Building $@
	$(QUIET)python3 $< $@

$(BEC_PROG) $(BEC_TOOL) $(BECKY_PROG): LDFLAGS = -Xlinker -Map=$(BEC_OBJDIR)/$@.map -Wa,-a > $(BEC_OBJDIR)/$@_prog.lst -mcrt=clib2 -lgcc -lc -lamiga $(CPU_68000)

$(BEC_PROG) $(BECKY_PROG) $(FLASH_PROG) $(ACONF_PROG) $(ASCAN_PROG) $(PCI_PROG) $(BEC_TOOL):
	@echo Building $@
	$(QUIET)$(CC) $^ $(LDFLAGS) -o $@

$(WELCOME_PROG) $(LINETEST_PROG):
	@echo Building $@
	$(QUIET)$(CC) $^ $(LDFLAGS_WELCOME) -o $@
	$(QUIET)$(STRIP) $@

$(APCIROM_PROG):
	@echo Building $@
	$(QUIET)$(CC) $(filter %.o,$^) $(LDFLAGS_ROM) -Xlinker -Map=$(ROM_OBJDIR)/$@.map -Wa,-a,-ad > $(ROM_OBJDIR)/$@.lst -nostartfiles -o $(ROM_OBJDIR)/$@
	$(QUIET)$(CC) $(filter %.o,$^) $(LDFLAGS_ROM) -Xlinker -Map=$(ROM_OBJDIR)/$@.map -Wa,-a,-ad > $(ROM_OBJDIR)/$@.lst -nostartfiles -Wl,-s -o $@

$(BECFS_PROG): $(BECFS_OBJS)
	@echo Building $@
	$(QUIET)$(CC) $(BECFS_OBJS) $(LDFLAGS_BECFS) -o $@

$(BECFSROM_PROG): $(BECFSROM_OBJS) becfsrom.ld
	@echo Building $@
	$(QUIET)$(CC) $(BECFSROM_OBJS) $(LDFLAGS_BECFSROM) -Xlinker -Map=$(BECFSROM_OBJDIR)/$@.map -o $(BECFSROM_OBJDIR)/$@
	$(QUIET)$(STRIP) -o $@ $(BECFSROM_OBJDIR)/$@

$(BECFSROM_PROG_D): $(BECFSROM_OBJS_D) becfsrom.ld
	@echo Building $@
	$(QUIET)$(CC) $(BECFSROM_OBJS_D) $(LDFLAGS_BECFSROM) -Xlinker -Map=$(BECFSROM_OBJDIR_D)/$@.map -o $(BECFSROM_OBJDIR_D)/$@
	$(QUIET)$(STRIP) -o $@ $(BECFSROM_OBJDIR_D)/$@

$(OBJDIR) $(BEC_OBJDIR) $(ROM_OBJDIR) $(BECFS_OBJDIR) $(BECFSROM_OBJDIR) $(BECFSROM_OBJDIR_D):
	mkdir -p $@

ZIPFILE := $(PROGVER).zip
LHAFILE := $(PROGVER).lha
DISK	:= $(PROGVER).adf

zip:
	@echo Building $(ZIPFILE)
	$(QUIET)rm -rf $(ZIPFILE) $(PROGVER)
	$(QUIET)mkdir $(PROGVER)
	$(QUIET)cp -p $(ALL_PROGS) $(PROGVER)/
	$(QUIET)zip -rq $(ZIPFILE) $(PROGVER)
	$(QUIET)rm -rf $(PROGVER)

lha:
	@echo Building $(LHAFILE)
	$(QUIET)rm -rf $(LHAFILE) $(PROGVER)
	$(QUIET)mkdir $(PROGVER)
	$(QUIET)cp -p $(ALL_PROGS) $(PROGVER)/
	$(QUIET)lha -aq2 $(LHAFILE) $(PROGVER)
	$(QUIET)rm -rf $(PROGVER)

adf:
	xdftool $(DISK) format "$(PROGVER)"
	xdftool $(DISK) makedir c
	xdftool $(DISK) write bec c/bec
	xdftool $(DISK) boot install

clean clean-all:
	@echo Cleaning
	@rm -rf $(OBJS) $(OBJDIR) $(BEC_OBJDIR) $(ROM_OBJDIR) $(BECFS_OBJDIR) $(BECFSROM_OBJDIR) $(BECFSROM_OBJDIR_D)

FLINT_FILE=flexelint.lnt
flint:
	flexelint -v -w3 -I/opt/amiga/m68k-amigaos/ndk-include -I/opt/amiga/m68k-amigaos/sys-include -I/opt/amiga/m68k-amigaos/clib2/include flexelint.lnt $(BEC_SRCS)
