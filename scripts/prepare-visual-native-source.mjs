// Produce a distinct camera-only Modelica source snapshot for native export.
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {dirname,resolve,join} from 'node:path';
import {rgbdSlamNativeSourceManifest as native} from '../src/modelica-slam-source-manifest.mjs';

const destination=resolve(process.argv[2]??'work/visual-native-source');
const root=resolve(import.meta.dirname,'..');
let replaced=false;
const sources=[];
const functionPath='models/Estimation/Localization/RGBDInertialLocalizationStep.mo';
for(const file of [...native.paths,'models/Vision/Matching/RGBDVisualFlowSelection.mo']){
  let source=(await readFile(join(root,file),'utf8')).replaceAll('\r\n','\n');
  if(file===functionPath){
    replaced=true;
    source=source.replace('  input Real depthUnits = 1.0 "Meters per depth sample; 1 for metric depth, SDK scale for Z16";',
      '  input Real depthUnits = 1.0 "Meters per depth sample; 1 for metric depth, SDK scale for Z16";\n  input Boolean indexedTracking = false;\n  input Real indexedEnabled[350] = zeros(350);');
    source=source.replace('pairRequested=imageOn and pairEligible > 0.5);',
      'pairRequested=imageOn and pairEligible > 0.5,indexedTracking=indexedTracking,indexedEnabled=indexedEnabled);');
    source=source.replace('  import ES15PredictHeldInterval = SLAM.Inertial.ES15PredictHeldInterval;\n','')
      .replace('  import SchmidtCorrectRelativePose = SLAM.Inertial.SchmidtCorrectRelativePose;\n','');
    source=source.replace(`  (pairValid,pairEligible,captureFresh) := SchmidtImagePairEligibility(
    referenceAvailable,referenceUsed,referenceEpoch,currentEpoch,lastUsedEpoch);`,`  // Separate images are independent RGB-D registrations, not reused Kalman corrections.
  pairValid := 1.0;
  pairEligible := if referenceAvailable > 0.5 and currentEpoch > referenceEpoch then 1.0 else 0.0;
  captureFresh := if currentEpoch > referenceEpoch then 1.0 else 0.0;`)
      .replace('currentEpoch > usedEpochAfterAttempt then 1.0 else 0.0);',
        'currentEpoch >= usedEpochAfterAttempt then 1.0 else 0.0);');
    const predictionStart=source.indexOf('  (predictionAccepted,transition,processCovariance,');
    const predictionEnd=source.indexOf('  // Visual diagnostics',predictionStart);
    if(predictionStart<0||predictionEnd<0)throw Error('Unsupported prediction source');
    source=source.slice(0,predictionStart)+`  // Camera-only prediction carries the last observed pose without extrapolation.
  // No accelerometer, gyroscope, gravity or bias inputs enter this path.
  predictionAccepted := if h > 0.0 and h <= 1.0 then 1.0 else 0.0;
  predictedPosition := position;
  predictedVelocity := zeros(3);
  predictedRotation := rotation;
  predictedCovariance := covariance;
  predictedCross := crossCovariance;
  transition := identity(15);
  processCovariance := zeros(15,15);
  substeps := 0;
`+source.slice(predictionEnd);
    const correctionStart=source.indexOf('  (observationAccepted,correctionNis,');
    const correctionEnd=source.indexOf('  // An eligible attempted pair',correctionStart);
    if(correctionStart<0||correctionEnd<0)throw Error('Unsupported correction source');
    source=source.slice(0,correctionStart)+`  // Pose comes directly from the existing depth-verified RGB-D registration.
  // Unobserved frames retain pose and cannot create new references or map points.
  observationAccepted := if predictionAccepted > 0.5 and pairEligible > 0.5
    and measurementEnabled > 0.5 and visual_valid > 0.5 then 1.0 else 0.0;
  nextPosition := if observationAccepted > 0.5 then visual_observedBodyPosition else position;
  nextRotation := if observationAccepted > 0.5 then visual_observedBodyRotation else rotation;
  nextVelocity := zeros(3);
  nextAccelBias := zeros(3);
  nextGyroBias := zeros(3);
  correctedCovariance := zeros(15,15);
  correctedCross := zeros(15,6);
  correctedReferenceCovariance := referenceCovariance;
  // Legacy record slots are retained for graph ABI compatibility only.
  for axis in 1:15 loop
    correctedCovariance[axis,axis] := 1e-6;
  end for;
  for row in 1:6 loop
    for column in 1:6 loop
      correctedCovariance[if row <= 3 then row else row+3,if column <= 3 then column else column+3] :=
        if observationAccepted > 0.5 then (visual_conditionalObservationCovariance[row,column]+visual_conditionalObservationCovariance[column,row]+referenceCovariance[row,column]+referenceCovariance[column,row])/2.0
        else covariance[if row <= 3 then row else row+3,if column <= 3 then column else column+3];
    end for;
  end for;
  captureRequest := if referenceAvailable < 0.5 or observationAccepted > 0.5 then captureRequest else 0.0;
`+source.slice(correctionEnd);
    source=source.replace('  nextLastUsedEpoch := usedEpochAfterAttempt;',
      '  nextLastUsedEpoch := if captureAccepted > 0.5 then lastUsedEpoch else usedEpochAfterAttempt;');
    source=source.replace('  if imageOn and SLAMExactRealEqual(imageCaptureRequested,1.0)',
      '  // Publication distinguishes a reference refresh from a correction receipt.\n  if captureAccepted > 0.5 then observationAccepted := 0.0; end if;\n  if imageOn and SLAMExactRealEqual(imageCaptureRequested,1.0)');
  }
  if(file==='models/Estimation/Localization/RGBDFastInertialLocalizationStep.mo'){
    source=source.replace('  Real selectionCount; Real selectionStatus; Real selectedCount;',
      '  Real selectionCount; Real selectionStatus; Real selectedCount; Boolean indexedTracking; Real indexedEnabled[350];');
    source=source.replace('  (nextPosition,',
      '  indexedTracking := false; indexedEnabled := zeros(350);\n  (nextPosition,');
    source=source.replace('featureScore=selectedFeatures[1:featureCapacity,3],depthUnits=depthUnits);',
      'featureScore=selectedFeatures[1:featureCapacity,3],depthUnits=depthUnits,indexedTracking=indexedTracking,indexedEnabled=indexedEnabled);');
  }
  if(file==='models/Estimation/Localization/RGBDFastInertialLocalizationStep.mo'){
    const begin=source.indexOf('  (nextPosition,');
    const tail='featureScore=selectedFeatures[1:featureCapacity,3],depthUnits=depthUnits,indexedTracking=indexedTracking,indexedEnabled=indexedEnabled);';
    const finish=source.indexOf(tail,begin)+tail.length;
    if(begin<0||finish<tail.length)throw Error('Native visual fallback call was not found');
    source=source.replace('algorithm\n',"  Real gate_observedBodyRotation[3,3];\n  Real gate_observedBodyPosition[3];\n  Real gate_valid;\n  Real gate_matchCount;\n  Real gate_registrationRms;\n  Real gate_registrationRejectionReason;\n  Real gate_currentIndex[featureCapacity];\n  Real gate_currentDescriptor[featureCapacity,descriptorSize];\n  Real gate_currentPoint[featureCapacity,3];\n  Real gate_currentEnabled[featureCapacity];\n  Real gate_currentFromReference[3,3];\n  Real gate_currentFromReferenceTranslation[3];\n  Real gate_relativeCovariance[6,6];\n  Real gate_conditionalObservationCovariance[6,6];\n  Real gate_relativeValid;\n  Real gate_uncertaintyRejectionReason;\n  Real gate_uncertaintyValidCount;\n  Real gate_uncertaintyInvalidCount;\n  Real gate_descriptionInvalidCount;\n  Real gate_matchingConfigurationValid;\n  Real gate_invalidReference;\n  Real gate_invalidCurrent;\n  Real gate_pairEnabled[featureCapacity];\n  Real gate_registrationAccepted;\n  Real gate_registrationValidCount;\n  Real gate_registrationInvalidCount;\n  Real gate_registrationRank;\n  Real gate_uncertaintyValid;\nalgorithm\n");
    source=source.slice(0,source.indexOf('  (nextPosition,'))+`
  // Keep the original global registration whenever its measured fit is valid.
  // Only the relative observation is inspected here: localization runs once.
  gate_relativeValid := 0.0;
  if imageOn and referenceAvailable > 0.5 then
    (gate_observedBodyRotation,gate_observedBodyPosition,gate_valid,gate_matchCount,gate_registrationRms,gate_registrationRejectionReason,gate_currentIndex,gate_currentDescriptor,gate_currentPoint,gate_currentEnabled,gate_currentFromReference,gate_currentFromReferenceTranslation,gate_relativeCovariance,gate_conditionalObservationCovariance,gate_relativeValid,gate_uncertaintyRejectionReason,gate_uncertaintyValidCount,gate_uncertaintyInvalidCount,gate_descriptionInvalidCount,gate_matchingConfigurationValid,gate_invalidReference,gate_invalidCurrent,gate_pairEnabled,gate_registrationAccepted,gate_registrationValidCount,gate_registrationInvalidCount,gate_registrationRank,gate_uncertaintyValid) := ObserveRGBDRelativeFrame(
      rgb=rgb,depth=depth,pixels=selectedFeatures[1:featureCapacity,1:2],activeCount=selectedCount,
      rgbCalibration=rgbCalibration,depthCalibration=depthCalibration,noiseReferenceFx=noiseReferenceFx,
      referenceDescriptor=referenceDescriptor,referencePoint=referencePoint,referenceEnabled=referenceEnabled,
      referenceCount=referenceCount,referenceRgbFocal={referenceRgbCalibration[1],referenceRgbCalibration[2]},
      referenceNoiseReferenceFx=referenceNoiseReferenceFx,imageEnabled=imageOn,
      disparityNoise=disparityNoise,baseline=baseline,referenceBodyPosition=referencePosition,
      referenceBodyRotation=referenceRotation,opticalToBody=opticalToBody,cameraOriginBody=cameraOriginBody,
      depthUnits=depthUnits,pairRequested=true);
    if gate_relativeValid < 0.5 then
      (selectedFeatures,selectedCount,indexedTracking,indexedEnabled) := RGBDVisualFlowSelection(
        rgb,selectedFeatures,referenceDescriptor,referencePixels,referenceEnabled,referenceAvailable,selectedCount);
    end if;
  end if;
`+source.slice(source.indexOf('  (nextPosition,'));

  }
  if(file==='models/Estimation/Localization/RGBDVisualRelativeObservation.mo'){
    source=source.replace('  input Boolean pairRequested = true', '  input Boolean indexedTracking = false;\n  input Real indexedEnabled[350] = zeros(350);\n  input Boolean pairRequested = true');
    source=source.replace('    (currentIndex,candidatePairEnabled,sourcePoint,targetPoint,matchCount,matchingConfigurationValid,',
      '    if not indexedTracking then\n    (currentIndex,candidatePairEnabled,sourcePoint,targetPoint,matchCount,matchingConfigurationValid,');
    source=source.replace('    // Sparse masks span',`    else
      matchingConfigurationValid := 1.0; invalidReference := 0.0; invalidCurrent := 0.0;
      // Slots followed by the photometric tracker retain their source identity.
      // The rounded patch is rechecked before the unchanged robust 3-D fit.
      currentIndex := zeros(featureCapacity); candidatePairEnabled := zeros(featureCapacity);
      sourcePoint := zeros(featureCapacity,3); targetPoint := zeros(featureCapacity,3);
      matchCount := 0.0;
      for slot in 1:featureCapacity loop
        if indexedEnabled[slot] > 0.5 and referenceEnabled[slot] > 0.5 and currentEnabled[slot] > 0.5
          and RGBDDescriptorDistance(referenceDescriptor[slot,:],currentDescriptor[slot,:]) <= 0.35 then
          currentIndex[slot] := slot; candidatePairEnabled[slot] := 1.0;
          sourcePoint[slot,:] := referencePoint[slot,:]; targetPoint[slot,:] := currentPoint[slot,:];
          matchCount := matchCount+1.0;
        end if;
      end for;
    end if;
    // Sparse masks span`);
  }
  if(file==='models/Estimation/Localization/RGBDLocalizationCatalog.mo'){
    source=source.replace('result.rejectionReason := 5; valid := ValidEstimator(proposed);',`result.rejectionReason := 5; valid := ValidEstimator(proposed);
            if not valid then
              // Preserve transactional refusal; identify its actual failed invariant.
              if not RGBDMapAnchors.ProperRotation(proposed.rotation) then
                result.rejectionReason := 51;
              elseif SLAMCovariancePSDCheck(proposed.covariance,1e-12) <> 1.0 then
                result.rejectionReason := 52;
              elseif proposed.referenceAvailable > 0.5 and not RGBDMapAnchors.ProperRotation(proposed.referenceRotation) then
                result.rejectionReason := 53;
              elseif proposed.referenceAvailable > 0.5 and SLAMCovariancePSDCheck(
                cat(1,cat(2,proposed.covariance,proposed.crossCovariance),
                  cat(2,transpose(proposed.crossCovariance),proposed.referenceCovariance)),1e-12) <> 1.0 then
                result.rejectionReason := 54;
              else
                result.rejectionReason := 55;
              end if;
            end if;`);
  }
  if(file==='models/Estimation/Localization/RGBDLocalizationProcessing.mo'){
    const end='  end Publish;';
    if(!source.includes(end))throw Error('Native publication endpoint not found');
    source=source.replace(end,`    // A refused visual proposal cannot consume pose/map state, but must not
    // leave the acquisition clock behind. Commit only a validated time receipt.
    if requested and not initializing and not result.accepted and imageOn then
      valid := RGBDGraphProcessing.Valid(previous)
        and RGBDLocalizationCatalog.CanAdvance(previous.estimator.localization,imageTime,h,false,true)
        and RGBDLocalizationCatalog.ImageFresh(previous.estimator.localization,imageEpoch,imageTime);
      if valid then
        candidate := previous;
        candidate.estimator.localization.predictionTime := imageTime;
        candidate.estimator.localization.steps := previous.estimator.localization.steps+1;
        candidate.estimator.localization.lastProcessedImageEpoch := imageEpoch;
        candidate.estimator.localization.lastProcessedImageTime := imageTime;
        (ledger,ledgerAccepted,result.ledgerReason) := RGBDGraphCaptureLedger.Advance(previous.captures,
          previous.estimator.localization.catalog,previous.estimator.localization.catalog,
          previous.estimator.localization.sourceRevision,candidate.estimator.localization.steps,true,true);
        candidate.captures := ledger;
        if ledgerAccepted and RGBDGraphProcessing.Valid(candidate) then
          result.next := candidate; result.accepted := true; result.reason := 7;
          // Preserve the inner refusal code for diagnostics; no motion receipt.
          result.publication.frameRejectionReason := 100+result.publication.rejectionReason;
          result.publication.next := candidate.estimator.localization;
          result.publication.accepted := true;
          result.publication.imageCompleted := true;
          result.publication.mappingAccepted := false;
          result.publication.mapDiagnostics := RGBDCatalogMapping.EmptyDiagnostics();
        end if;
      end if;
    end if;
  end Publish;`);
  }
  if(file==='models/SLAM/RGBDFastSLAMInterface.mo')
    source=source.replace('  output Integer retiredLoopFactors;','  output Integer retiredLoopFactors;\n  output Real visualCovarianceDiagnostic[15,15];');
  if(file==='models/SLAM/RGBDFastSLAMStep.mo'){
    source=source.replace('retiredLoopFactors) =','retiredLoopFactors,visualCovarianceDiagnostic) =')
      .replace('  output Integer retiredLoopFactors;','  output Integer retiredLoopFactors;\n  output Real visualCovarianceDiagnostic[15,15];')
      .replace('  publication := RGBDLocalizationProcessing.Publish','  visualCovarianceDiagnostic := proposed.covariance;\n  publication := RGBDLocalizationProcessing.Publish');
  }
  if(file==='models/SLAM/RGBDFastSLAMStep.mo'){
    source=source.replace('observationAccepted := if publication.accepted then producerObservationAccepted else 0.0;',
      'observationAccepted := if publication.accepted and publication.reason <> 7 then producerObservationAccepted else 0.0;');
    source=source.replace('captureAccepted := if publication.accepted then producerCaptureAccepted else 0.0;',
      'captureAccepted := if publication.accepted and publication.reason <> 7 then producerCaptureAccepted else 0.0;');
  }
  if(file==='models/Estimation/Localization/RGBDFastInertialLocalizationStep.mo'
    &&!source.includes('depthUnits=depthUnits,indexedTracking=indexedTracking,indexedEnabled=indexedEnabled);'))
    throw Error('Native flow correspondence mask was not connected');
  source=source.replace('valid := h > 0.0 and h <= 0.2;', 'valid := h > 0.0 and h <= 1.0;');
  sources.push(source);
  await mkdir(dirname(join(destination,file)),{recursive:true});
  await writeFile(join(destination,file),source);
}
if(!replaced)throw new Error('Visual localizer was absent from native source inventory');
const model='D435VisualStep';
const assembled=sources.join(native.separator)+'\nmodel '+model+'\n  extends RGBDFastSLAMStep(imageHeight=240,imageWidth=424,channelCount=3,depthUnits=0.001);\nend '+model+';\n';
await writeFile(join(destination,'visual.mo'),assembled);
console.log(destination);
