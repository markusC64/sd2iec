#!/usr/bin/perl
#
# maxslots.pl - give sd2iec configs the largest useful partition count
#
# Usage: maxslots.pl [-n] configs/config-*
#
#   -n   only show what would change
#
# The multi-drive code has at most 16 drive slots (md_slot_imgroot is
# 16 bits), the EEPROM file system takes one partition more. So the
# largest useful CONFIG_MAX_PARTITIONS is 16, or 17 with
# CONFIG_HAVE_EEPROMFS=y.
#
# A config is raised to that only if it has a P00 cache: the cache is
# made smaller by the RAM the additional partitions need, so the RAM
# usage stays about the same. Without a P00 cache there is nothing to
# take the RAM from, such a config stays as it is.
#
# RAM of one more partition (and slot), estimated from the structures:
#   partition_t                         53 bytes (AVR), 72 (32 bit)
#   multi-drive: dev, drv, root          6
#   containers: owner, base, size        5
#   DHD: base 32 instead of 16 bit       2
# The cache is rounded down to whole entries of 20 bytes.
#
# Only the lines CONFIG_MAX_PARTITIONS and CONFIG_P00CACHE_SIZE are
# changed, everything else (comments, line ends) stays as it is.

use strict;
use warnings;

my $dry = 0;
if (@ARGV && $ARGV[0] eq '-n') {
    $dry = 1;
    shift @ARGV;
}
die "usage: $0 [-n] config...\n" unless @ARGV;

my $P00_ENTRY = 20;      # bytes per P00 cache entry (p00name_t)
my $V_BITMAP  = 8160;    # V lends the cache as bitmap from this size on

my $status = 0;

foreach my $file (@ARGV) {
    open(my $in, '<', $file) or do { warn "$file: $!\n"; $status = 1; next };
    binmode $in;
    my @lines = <$in>;
    close $in;

    # the effective (last) value of each CONFIG_ line
    my %cfg;
    foreach (@lines) {
        $cfg{$1} = $2 if /^\s*(CONFIG_\w+)\s*=\s*(\S*)/;
    }

    my $parts = $cfg{CONFIG_MAX_PARTITIONS};
    unless (defined $parts && $parts =~ /^\d+$/) {
        print "$file: no CONFIG_MAX_PARTITIONS, skipped\n";
        next;
    }

    my $eefs   = ($cfg{CONFIG_HAVE_EEPROMFS} // '') eq 'y';
    my $target = $eefs ? 17 : 16;

    if ($parts >= $target) {
        print "$file: $parts partitions, nothing to do\n";
        next;
    }

    my $p00 = ($cfg{CONFIG_P00CACHE} // '') eq 'y';
    my $size = $cfg{CONFIG_P00CACHE_SIZE};
    unless ($p00 && defined $size && $size =~ /^\d+$/) {
        print "$file: no P00 cache, $parts partitions left as they are\n";
        next;
    }

    my $mcu   = $cfg{CONFIG_MCU} // '';
    my $avr   = $mcu =~ /^atmega/;
    my $cost  = $avr ? 53 : 72;
    $cost += 6 if ($cfg{CONFIG_MULTIDRIVE}    // '') eq 'y';
    $cost += 5 if ($cfg{CONFIG_MD_CONTAINERS} // '') eq 'y';
    $cost += 2 if ($cfg{CONFIG_MD_DHD}        // '') eq 'y';

    my $more    = $target - $parts;
    my $newsize = $size - $more * $cost;
    $newsize -= $newsize % $P00_ENTRY;

    if ($newsize <= 0) {
        print "$file: P00 cache of $size bytes too small for $more more partitions, skipped\n";
        $status = 1;
        next;
    }

    printf "%s: partitions %d -> %d, P00 cache %d -> %d (%d bytes per partition)\n",
           $file, $parts, $target, $size, $newsize, $cost;
    if ($size >= $V_BITMAP && $newsize < $V_BITMAP) {
        print "$file: warning: P00 cache below $V_BITMAP bytes, V no longer borrows it for large DNPs\n";
    }

    next if $dry;

    # change every active line of the two settings, keep the line ends
    foreach (@lines) {
        s/^(\s*CONFIG_MAX_PARTITIONS\s*=\s*)\d+/${1}$target/;
        s/^(\s*CONFIG_P00CACHE_SIZE\s*=\s*)\d+/${1}$newsize/;
    }

    open(my $out, '>', $file) or do { warn "$file: $!\n"; $status = 1; next };
    binmode $out;
    print $out @lines;
    close $out or do { warn "$file: $!\n"; $status = 1 };
}

exit $status;
