# Runs in xsdb (part of Vivado). board/pe_host.py JtagTransport starts it and talks to it over
# stdin/stdout, one line per command; replies start with "@@ok" or "@@err".
#   open <max_hz>   connect to hw_server (started if needed), pick the xc7z020, set TCK
#   scan <bits>     USER4, then one DR scan; first character is shifted first. Returns TDO bits
#   idle <ns>       nothing to do on hardware (the simulation uses it)
#   quit
proc do_open {max_hz} {
    connect
    set f {name =~ "xc7z020*"}
    if {[catch {jtag targets -set -filter $f -timeout 10} e]} {
        error "no single xc7z020 on the JTAG chain ($e). Seen: [jtag targets]"
    }
    set best 0
    foreach hz [jtag frequency -list] {
        if {[string is integer -strict $hz] && $hz <= $max_hz && $hz > $best} { set best $hz }
    }
    if {$best == 0} { error "cable has no TCK rate at or below $max_hz Hz: [jtag frequency -list]" }
    jtag frequency $best
    return "tck $best"
}
proc do_scan {bits} {
    set s [jtag sequence]
    # USER4 = 6'b100011 on 7-series
    $s irshift -state IDLE -integer 6 35
    $s drshift -state IDLE -capture -bits [string length $bits] $bits
    set code [catch {$s run -bits} r]
    $s delete
    if {$code} { error $r }
    return [join $r ""]
}
puts "@@ok ready"
flush stdout
while {[gets stdin line] >= 0} {
    set line [string trim $line]
    set arg [lindex $line 1]
    set code [catch {
        switch -- [lindex $line 0] {
            open    { do_open $arg }
            scan    { do_scan $arg }
            idle    { set x "" }
            quit    { exit }
            default { error "unknown command" }
        }
    } r]
    puts "[expr {$code ? "@@err" : "@@ok"}] [string map {\n { | } \r {}} $r]"
    flush stdout
}
exit
