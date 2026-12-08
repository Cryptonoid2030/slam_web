function RGBDVisualPatch
  input Real gray[:,:]; input Real pixel[2];
  output Boolean valid; output Real descriptor[49]; output Real jacobian[49,2];
protected
  Real samples[49]; Real gradient[49,2]; Real centered[49]; Real meanValue;
  Real meanGradient; Real projection; Real energy; Real norm;
  Real x; Real y; Real fx; Real fy; Real a; Real b; Real c; Real d;
  Integer ix; Integer iy; Integer k;
algorithm
  descriptor := zeros(49); jacobian := zeros(49,2);
  samples := zeros(49); gradient := zeros(49,2);
  valid := pixel[1] >= 3 and pixel[1] < size(gray,2)-4
    and pixel[2] >= 3 and pixel[2] < size(gray,1)-4;
  if valid then
    for row in 1:7 loop
      for column in 1:7 loop
        k := (row-1)*7+column;
        x := pixel[1]+column-4; y := pixel[2]+row-4;
        ix := integer(floor(x)); iy := integer(floor(y)); fx := x-ix; fy := y-iy;
        a := gray[iy+1,ix+1]; b := gray[iy+1,ix+2]; c := gray[iy+2,ix+1]; d := gray[iy+2,ix+2];
        valid := valid and a >= 0 and a <= 1 and b >= 0 and b <= 1 and c >= 0 and c <= 1 and d >= 0 and d <= 1;
        samples[k] := (1-fy)*((1-fx)*a+fx*b)+fy*((1-fx)*c+fx*d);
        gradient[k,1] := (1-fy)*(b-a)+fy*(d-c);
        gradient[k,2] := (1-fx)*(c-a)+fx*(d-b);
      end for;
    end for;
    meanValue := sum(samples)/49.0;
    centered := samples-fill(meanValue,49); energy := sum(centered.*centered);
    valid := valid and energy >= 49.0*0.002^2 and energy <= 49.0;
    if valid then
      norm := sqrt(energy); descriptor := centered/norm;
      for axis in 1:2 loop
        meanGradient := sum(gradient[:,axis])/49.0;
        projection := sum(centered.*gradient[:,axis])/energy;
        jacobian[:,axis] := (gradient[:,axis]-fill(meanGradient,49)-centered*projection)/norm;
      end for;
    end if;
  end if;
end RGBDVisualPatch;

// Bounded native form of the repository's normalized patch Gauss-Newton tracker.
// Full image/depth registration remains the authority for camera motion.
function RGBDVisualTrack
  input Real gray[:,:]; input Real reference[49]; input Real seed[2];
  output Boolean accepted; output Real pixel[2];
protected
  Real current[2]; Real descriptor[49]; Real jacobian[49,2]; Real energy;
  Real residual[49]; Real normal[2,2]; Real rhs[2]; Real determinant;
  Real traceValue; Real discriminant; Real lo; Real hi; Real step[2]; Real length;
  Real trial[2]; Real trialDescriptor[49]; Real trialJacobian[49,2]; Real trialEnergy;
  Real cost; Real trialCost; Real scale;
  Boolean running; Boolean valid; Boolean converged; Boolean moved; Boolean trialValid;
algorithm
  accepted := false; pixel := zeros(2); current := seed; converged := false;
  running := abs(sum(reference.*reference)-1.0) <= 1e-8 and abs(sum(reference)) <= 1e-8;
  cost := 1e30;
  for iteration in 1:20 loop
    if running then
      (valid,descriptor,jacobian) := RGBDVisualPatch(gray,current);
      if not valid then running := false;
      else
        residual := descriptor-reference; cost := sum(residual.*residual);
        normal := transpose(jacobian)*jacobian; rhs := transpose(jacobian)*residual;
        traceValue := normal[1,1]+normal[2,2];
        discriminant := sqrt(max(0.0,(normal[1,1]-normal[2,2])^2+4.0*normal[1,2]^2));
        lo := (traceValue-discriminant)/2.0; hi := (traceValue+discriminant)/2.0;
        determinant := normal[1,1]*normal[2,2]-normal[1,2]*normal[2,1];
        if lo < 1e-6 or lo < 0.001*hi or determinant <= 0.0 then running := false;
        else
          step := {normal[1,2]*rhs[2]-normal[2,2]*rhs[1],normal[2,1]*rhs[1]-normal[1,1]*rhs[2]}/determinant;
          length := sqrt(sum(step.*step));
          if length <= 0.001 then converged := true; running := false;
          elseif not (length >= 0.0 and length <= 1e6) then running := false;
          else
            if length > 1.0 then step := step/length; end if;
            scale := 1.0; moved := false;
            for backtrack in 1:8 loop
              if not moved then
                trial := current+scale*step;
                if sum((trial-seed).^2) <= 256.0 then
                  (trialValid,trialDescriptor,trialJacobian) := RGBDVisualPatch(gray,trial);
                  if trialValid then
                    residual := trialDescriptor-reference; trialCost := sum(residual.*residual);
                    if trialCost < cost then current := trial; moved := true; end if;
                  end if;
                end if;
                scale := scale/2.0;
              end if;
            end for;
            if not moved then running := false; end if;
          end if;
        end if;
      end if;
    end if;
  end for;
  accepted := converged and cost <= 0.2;
  if accepted then pixel := current; end if;
end RGBDVisualTrack;

// Camera-only patch tracking before native RGB-D registration.
// Uses measured image patches and depth; no inertial or velocity prediction.
function RGBDVisualFlowSelection
  input Real rgb[:,:,:];
  input Real detected[350,3];
  input Real referenceDescriptor[350,49];
  input Real referencePixels[350,2];
  input Real referenceEnabled[350];
  input Real referenceAvailable;
  input Real detectedCount;
  output Real selected[350,3];
  output Real selectedCount;
  output Boolean indexedTracking;
  output Real trackedEnabled[350];
protected
  Real gray[size(rgb,1),size(rgb,2)];
  Real tracked[350,2]; Boolean usable[350];
  Boolean accepted; Real pixel[2]; Integer reason; Integer iterations;
  Real ssd; Real eigenvalue; Integer count; Integer candidate; Boolean separate;

algorithm
  selected := detected; selectedCount := detectedCount; indexedTracking := false; trackedEnabled := zeros(350);
  if referenceAvailable >= 0.5 then
  gray := (rgb[:,:,1]+rgb[:,:,2]+rgb[:,:,3])/(3.0*255.0);
  tracked := zeros(350,2); usable := fill(false,350); count := 0;

  for slot in 1:350 loop
    if referenceEnabled[slot] > 0.5 then
      (accepted,pixel) := RGBDVisualTrack(
        gray,referenceDescriptor[slot,:],referencePixels[slot,:]);
      if accepted then
        tracked[slot,:] := {floor(pixel[1]+0.5),floor(pixel[2]+0.5)};
        separate := true;
        for other in 1:slot-1 loop
          if usable[other] then
            separate := separate and sum((tracked[slot,:]-tracked[other,:]).^2) >= 4.0;
          end if;
        end for;
        usable[slot] := separate;
        if separate then count := count+1; end if;
      end if;
    end if;
  end for;
  // If local patch tracking fails, retain the original global descriptor path.
  if count >= 6 then
  indexedTracking := true; selected := zeros(350,3); selectedCount := 350.0;
  for slot in 1:350 loop
    selected[slot,1:2] := {-1.0,-1.0};
    if usable[slot] then selected[slot,:] := {tracked[slot,1],tracked[slot,2],1.0}; trackedEnabled[slot] := 1.0; end if;
  end for;
  // Replenish empty slots from actual FAST detections without duplicating tracks.
  candidate := 1;
  for slot in 1:350 loop
    if not usable[slot] then
      separate := false;
      for attempt in 1:350 loop
        if candidate <= integer(detectedCount) and not separate then
        separate := true;
        for other in 1:350 loop
          if selected[other,1] >= 0.0 then
            separate := separate and sum((detected[candidate,1:2]-selected[other,1:2]).^2) >= 9.0;
          end if;
        end for;
        if separate then selected[slot,:] := detected[candidate,:]; end if;
        candidate := candidate+1;
        end if;
      end for;
    end if;
  end for;
  end if;
  end if;
end RGBDVisualFlowSelection;
