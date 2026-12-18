// Display logic only. Never enable a charger or drive the robot.
function batteryFace({soc, plugged, charging, full, fault, fresh}) {
  if (fault || (charging && (full || !plugged))) return {label:'Fault',value:'!',color:'#ff846d'};
  if (!fresh || !Number.isFinite(soc) || soc<0 || soc>100)
    return {label:'No reading',value:'—',color:'#e0b279'};
  const label=charging?'Charging':plugged?(full?'Full':'Paused'):'Battery';
  return {label,value:Math.floor(soc)+'%',color:charging?'#6ee7ce':'#c2ceff'};
}
if (typeof module!=='undefined') module.exports=batteryFace;
