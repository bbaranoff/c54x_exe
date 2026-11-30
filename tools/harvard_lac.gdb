# The only writable setting exposed here is the emulator's existing SI3 LAC
# switch. This is a host c54x_exe debugging session, not the ARM GDB stub.
define harvard_lac
  if sizeof('pont.c'::ombre_descendante::lac) != 4
    echo Unexpected type for the DSP LAC setting.\n
    quit 1
  end
  if $argc == 2
    set $lac_before = 'pont.c'::ombre_descendante::lac
    if $lac_before == $arg0
      set variable 'pont.c'::ombre_descendante::lac = $arg1
    else
      if $lac_before != $arg1
        printf "The DSP LAC setting changed to %d; leaving it alone.\n", $lac_before
        quit 1
      end
    end
  end
  printf "HARVARD_LAC %d\n", 'pont.c'::ombre_descendante::lac
end
